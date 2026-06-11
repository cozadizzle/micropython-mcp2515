from machine import Pin, SPI
import time
from .constants import REG, MODE, BITRATE, ERROR, TXB, RXB, RX, INTF


class CANMessage:
    def __init__(self, can_id: int = 0, data: bytes = b"", extended: bool = False):
        self.can_id = can_id
        self.data = data
        self.extended = extended
        self.timestamp = time.ticks_ms()


class MCP2515:
    def __init__(self, spi: SPI, cs: Pin, int_pin: Pin = None):
        self.spi = spi
        self.cs = cs
        self.int_pin = int_pin
        self.cs.init(Pin.OUT, value=1)
        if self.int_pin:
            self.int_pin.init(Pin.IN, Pin.PULL_UP)

        # State for re-entrant begin/recover and debug
        self._last_cnf = None
        self._debug_recv = False  # set True (or via enable_debug_recv) to dump raw regs in recv() for car diag

    def _write_register(self, address: int, value: int):
        self.cs.value(0)
        self.spi.write(bytes([0x02, address, value]))
        self.cs.value(1)

    def _read_register(self, address: int) -> int:
        self.cs.value(0)
        self.spi.write(bytes([0x03, address]))
        data = self.spi.read(1)
        self.cs.value(1)
        return data[0]

    def _modify_register(self, address: int, mask: int, data: int):
        self.cs.value(0)
        self.spi.write(bytes([0x05, address, mask, data]))
        self.cs.value(1)

    def reset(self):
        self.cs.value(0)
        self.spi.write(b'\xC0')
        self.cs.value(1)
        time.sleep_ms(10)

    def begin(self, bitrate: int = 500000, clock: int = 8000000, mode: int = MODE.NORMAL) -> int:
        self.reset()
        self._write_register(REG.CANCTRL, MODE.CONFIG)

        key = (clock, bitrate)
        if key not in BITRATE:
            return ERROR.WRONG_BITRATE

        cnf1, cnf2, cnf3 = BITRATE[key]
        self._last_cnf = (cnf1, cnf2, cnf3)
        self._write_register(REG.CNF1, cnf1)
        self._write_register(REG.CNF2, cnf2)
        self._write_register(REG.CNF3, cnf3)

        # Configure RX buffers for receive-any (critical: was missing entirely).
        # Must be done while still in CONFIG mode, before final mode switch.
        # RXM1|RXM0 (0x60) = receive all msgs (ignore filters/masks per datasheet).
        # BUKT (0x04) on RXB0 enables rollover to RXB1 if RXB0 full.
        # This ensures frames are not dropped before they reach buffers (root cause of 0 frames seen).
        # Zero masks for clean state (RXM=11 bypasses but explicit is defensive).
        self._write_register(RXB.CTRL[0], RX.RXM1 | RX.RXM0 | RX.BUKT)
        self._write_register(RXB.CTRL[1], RX.RXM1 | RX.RXM0)
        self._write_register(REG.RXM0SIDH, 0)
        self._write_register(REG.RXM0SIDL, 0)
        self._write_register(REG.RXM1SIDH, 0)
        self._write_register(REG.RXM1SIDL, 0)

        self._write_register(REG.CANCTRL, mode)

        if (self._read_register(REG.CANSTAT) & 0xE0) != mode:
            return ERROR.FAILINIT
        return ERROR.OK

    # ==================== STATUS ====================
    def get_status(self) -> dict:
        canstat = self._read_register(REG.CANSTAT)
        eflg = self._read_register(REG.EFLG)
        canintf = self._read_register(REG.CANINTF)

        return {
            "mode": canstat & 0xE0,
            "last_interrupt": canstat & 0x0E,
            "error_flags": eflg,
            "interrupt_flags": canintf,
            "bus_off": bool(eflg & 0x20),
            "rx_overflow": bool(eflg & 0xC0),
            "tx_error_passive": bool(eflg & 0x10),
            "rx_error_passive": bool(eflg & 0x08),
        }

    def print_status(self):
        """Print human-readable status with colors"""
        status = self.get_status()
        
        BOLD   = "\033[1m"
        CYAN   = "\033[96m"
        YELLOW = "\033[93m"
        RESET  = "\033[0m"

        print(f"\n{BOLD}{CYAN}=== MCP2515 Status ==={RESET}")
        print(f"Mode: {YELLOW}{hex(status['mode'])}{RESET}")
        print(f"Last Interrupt: {YELLOW}{hex(status['last_interrupt'])}{RESET}")
        print(f"Bus Off: {YELLOW}{status['bus_off']}{RESET}")
        print(f"RX Overflow: {YELLOW}{status['rx_overflow']}{RESET}")
        print(f"TX Error Passive: {YELLOW}{status['tx_error_passive']}{RESET}")
        print(f"RX Error Passive: {YELLOW}{status['rx_error_passive']}{RESET}")
        print(f"Error Flags: {YELLOW}{hex(status['error_flags'])}{RESET}")
        print(f"Interrupt Flags: {YELLOW}{hex(status['interrupt_flags'])}{RESET}")
        print(f"{BOLD}{CYAN}======================{RESET}")

    def check_and_recover(self) -> bool:
        status = self.get_status()
        if status["bus_off"]:
            # Colors local (avoid UnboundLocal from print_status scope; makes recover standalone)
            YELLOW = "\033[93m"
            RESET = "\033[0m"
            print(f"{YELLOW}[MCP2515] Bus-off detected! Recovering...{RESET}")
            self.reset()
            self._write_register(REG.CANCTRL, MODE.CONFIG)
            if self._last_cnf:
                cnf1, cnf2, cnf3 = self._last_cnf
                self._write_register(REG.CNF1, cnf1)
                self._write_register(REG.CNF2, cnf2)
                self._write_register(REG.CNF3, cnf3)
            # Re-apply RX buffer "receive all + rollover" config (otherwise recovery leaves chip deaf)
            self._write_register(RXB.CTRL[0], RX.RXM1 | RX.RXM0 | RX.BUKT)
            self._write_register(RXB.CTRL[1], RX.RXM1 | RX.RXM0)
            self._write_register(REG.CANCTRL, MODE.NORMAL)
            time.sleep_ms(50)
            return True
        return False

    # ==================== SEND ====================
    def send(self, msg: CANMessage) -> int:
        self.check_and_recover()  # Auto-recover if needed
        for i in range(3):
            if (self._read_register(TXB.CTRL[i]) & 0x08) == 0:
                can_id = msg.can_id
                if msg.extended:
                    self._write_register(TXB.SIDH[i], (can_id >> 21) & 0xFF)
                    self._write_register(TXB.SIDL[i], ((can_id >> 13) & 0xE0) | 0x08 | ((can_id >> 16) & 0x03))
                else:
                    self._write_register(TXB.SIDH[i], (can_id >> 3) & 0xFF)
                    self._write_register(TXB.SIDL[i], (can_id & 0x07) << 5)

                self._write_register(TXB.DLC[i], len(msg.data) & 0x0F)
                for j, b in enumerate(msg.data[:8]):
                    self._write_register(TXB.D0[i] + j, b)

                self._modify_register(TXB.CTRL[i], 0x08, 0x08)
                return ERROR.OK
        return ERROR.ALLTXBUSY

    # ==================== RECEIVE ====================
    def recv(self):
        """Poll for received CAN frame.

        Uses CANINTF.RXnIF flags (the correct interrupt bits set by hardware on rx)
        instead of polling RXB.CTRL FILHIT (which is a post-reception status, not the
        trigger for "message present"). Clears via CANINTF modify, not CTRL.

        This was the main reason recv() returned NOMESSAGE even with traffic present.
        Debug hook: if self._debug_recv, dumps raw CANINTF + RXBCTRL on every call.
        """
        canintf = self._read_register(REG.CANINTF)
        if self._debug_recv:
            r0 = self._read_register(RXB.CTRL[0])
            r1 = self._read_register(RXB.CTRL[1])
            print(f"[MCP2515] recv poll: CANINTF=0x{canintf:02X} RXB0CTRL=0x{r0:02X} RXB1CTRL=0x{r1:02X}")

        for i in range(2):
            if canintf & (INTF.RX0IF if i == 0 else INTF.RX1IF):
                sidh = self._read_register(RXB.SIDH[i])
                sidl = self._read_register(RXB.SIDL[i])

                if sidl & 0x08:
                    can_id = (sidh << 21) | ((sidl & 0xE0) << 13) | ((sidl & 0x03) << 16)
                    can_id |= (self._read_register(RXB.EID8[i]) << 8) | self._read_register(RXB.EID0[i])
                    extended = True
                else:
                    can_id = (sidh << 3) | (sidl >> 5)
                    extended = False

                dlc = self._read_register(RXB.DLC[i]) & 0x0F
                dlc = min(dlc, 8)
                data = bytearray(dlc)
                for j in range(dlc):
                    data[j] = self._read_register(RXB.D0[i] + j)

                self._modify_register(REG.CANINTF, (INTF.RX0IF if i == 0 else INTF.RX1IF), 0x00)
                return ERROR.OK, CANMessage(can_id, bytes(data), extended)  # bytes() here is cheap since we control the size

        return ERROR.NOMESSAGE, None

    def set_mode(self, mode: int):
        self._write_register(REG.CANCTRL, mode)

    def set_normal_mode(self):
        self.set_mode(MODE.NORMAL)

    def set_loopback_mode(self):
        self.set_mode(MODE.LOOPBACK)

    def set_listenonly_mode(self):
        self.set_mode(MODE.LISTENONLY)

    def enable_debug_recv(self, enabled: bool = True):
        """Public helper to toggle raw recv debug (sets self._debug_recv).

        Call e.g. can.enable_debug_recv(True) before a listen loop to see
        CANINTF/RXBCTRL values on every poll. Useful for verifying frames
        reach the MCP2515 on the car (Volvo 250kbps etc). Turn off for normal use.
        """
        self._debug_recv = bool(enabled)
