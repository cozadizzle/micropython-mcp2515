__version__ = "0.3.1"

from machine import Pin, SPI
import time
from .constants import REG, MODE, BITRATE, ERROR, TXB, RXB, RX, INTF, TX, FILTER, EFLG, ERROR_STR, MCP2515Error, BusOffError, WrongBitrateError, InitError, AllTxBusyError, NoMessageError, CMD, STAT, RXSTAT, CANCTRL


class CANMessage:
    def __init__(self, can_id: int = 0, data: bytes = b"", extended: bool = False, rtr: bool = False):
        self.can_id = can_id
        self.data = data
        self.extended = extended
        self.rtr = rtr
        self.timestamp = time.ticks_ms()


class MCP2515:
    def __init__(self, spi: SPI, cs: Pin, int_pin: Pin = None, use_irq: bool = False, rx_buffer=None):
        """Initialize MCP2515 driver.

        rx_buffer: optional pre-allocated buffer (typically bytearray of len >= 8) for received
        CAN payload data. If provided and sufficiently large for a frame's DLC, recv() will
        copy the payload bytes into it (at [0:dlc]) and use a memoryview slice for CANMessage.data
        (avoids per-recv heap allocation for the data bytes, reducing pressure on embedded).
        If None (default) or too small, falls back to allocating a fresh bytes object exactly
        as before -- 100% backward compatible, no behavior change for existing callers.
        """
        self.spi = spi
        self.cs = cs
        self.int_pin = int_pin
        self._use_irq = False
        self._rx_pending = False
        self.cs.init(Pin.OUT, value=1)
        if self.int_pin:
            self.int_pin.init(Pin.IN, Pin.PULL_UP)
            if use_irq:
                self._use_irq = True
                # IRQ handler is minimal: just set flag (required for MicroPython IRQ context limits).
                # Falling edge because MCP2515 ~INT is active-low.
                self.int_pin.irq(trigger=Pin.IRQ_FALLING, handler=self._irq_handler)

        # State for re-entrant begin/recover and debug
        self._last_cnf = None
        self._original_mode = None  # mode passed to begin(); used by check_and_recover() to restore desired mode (NORMAL/LISTENONLY/LOOPBACK/etc) instead of hardcoding
        self._one_shot = False  # one-shot (OSM) state for begin() kwarg + recovery; default False = prior retry behavior (additive only)
        self._debug_recv = False  # set True (or via enable_debug_recv) to dump raw regs in recv() for car diag

        # Enhanced error tracking (while keeping *all* prior integer ERROR return values 100% unchanged for compat/speed)
        self.last_error = ERROR.OK  # set by all public error-returning methods via _ret(); init to OK; also readable by user + used by strerror()

        # Optional pre-allocated receive buffer for payload data (see docstring + recv()).
        # Stored as-is; only used if len >= dlc on a given recv (supports reuse across frames).
        # Kept private; user retains their reference to the buffer they passed for direct access if desired.
        self._rx_buffer = rx_buffer

    def _irq_handler(self, pin):
        """Internal IRQ callback (called from Pin.irq on falling edge).
        Sets pending flag so that wait_for_rx() or recv() can react without polling the pin.
        Keep extremely short; no I/O or allocation if possible.
        """
        self._rx_pending = True

    def _write_register(self, address: int, value: int):
        self.cs.value(0)
        self.spi.write(bytes([CMD.WRITE, address, value]))
        self.cs.value(1)

    def _read_register(self, address: int) -> int:
        self.cs.value(0)
        self.spi.write(bytes([CMD.READ, address]))
        data = self.spi.read(1)
        self.cs.value(1)
        return data[0]

    def _modify_register(self, address: int, mask: int, data: int):
        self.cs.value(0)
        self.spi.write(bytes([CMD.BIT_MODIFY, address, mask, data]))
        self.cs.value(1)

    # ==================== BURST / SEQUENTIAL SPI HELPERS (performance optimization) ====================
    # These use the MCP2515's native sequential read/write (single CS low, cmd+addr, then N bytes).
    # Replaces multiple per-register CS-toggle + bytes() allocs in hot paths (send data, recv frame).
    # Benefits: lower SPI bus latency (fewer transactions), fewer heap allocs (critical on MicroPython/ESP32),
    # higher throughput for CAN frames especially with 8-byte payloads.
    # Must be private (_); public API/behavior/debug unchanged.
    # Use same cmd bytes (0x02 write, 0x03 read) as the single-register versions for consistency.
    # Defensive: handle bytes (preferred) or list-of-int for write (common from loops/slices).
    # These are only for contiguous register blocks (e.g. TXBnD0.. or RXBnSIDH..D7).

    def _write_registers(self, start_address: int, data):
        """Burst write starting at address: command 0x02 + addr + data bytes (sequential).
        'data' may be bytes/bytearray (efficient) or list/tuple of int 0-255.
        """
        if isinstance(data, (list, tuple)):
            data = bytes(data)
        # else: assume bytes-like; if not, spi.write will error (defensive, matches prior patterns)
        self.cs.value(0)
        self.spi.write(bytes([CMD.WRITE, start_address]) + data)
        self.cs.value(1)

    def _read_registers(self, start_address: int, n: int) -> bytes:
        """Burst read N bytes starting at address: command 0x03 + addr, then spi.read(n).
        Returns a bytes object (length exactly n). Single CS transaction.
        """
        self.cs.value(0)
        self.spi.write(bytes([CMD.READ, start_address]))
        data = self.spi.read(n)
        self.cs.value(1)
        return data

    # ==================== FAST STATUS COMMANDS (READ STATUS 0xA0, RX STATUS 0xB0) ====================
    # These are the core of this task: single-byte SPI commands (no address byte) + 1-byte read.
    # Much lighter than _read_register (cmd+addr+read1) for polling RX pending or TX availability.
    # Burst-friendly (CS low, 1 cmd byte, read 1, CS high).
    # Private _ versions used internally in hot paths; public wrappers for user access (additive).
    # Bit masks live in constants.STAT (for read) and RXSTAT (for rx_status); see there for details.
    # All integrations below are additive: existing CANINTF reads for debug/full flags, return values,
    # IRQ, filters, recovery, ext/RTR, etc. are fully preserved.

    def _read_status(self) -> int:
        """Internal: fast READ STATUS (CMD.READ_STATUS = 0xA0). Returns status byte (no addr).
        Used to accelerate RX pending checks (recv/wait_for_rx) and TX free checks (send).
        """
        self.cs.value(0)
        self.spi.write(bytes([CMD.READ_STATUS]))
        data = self.spi.read(1)
        self.cs.value(1)
        return data[0]

    def _rx_status(self) -> int:
        """Internal: fast RX STATUS (CMD.RX_STATUS = 0xB0). Returns RX info byte (no addr).
        """
        self.cs.value(0)
        self.spi.write(bytes([CMD.RX_STATUS]))
        data = self.spi.read(1)
        self.cs.value(1)
        return data[0]

    # Public thin wrappers read_status/rx_status (and their _ privates) per spec for High Priority #1.

    def _ret(self, code: int) -> int:
        """Internal helper: record the error code in self.last_error *and* return it.
        Called from *every* path in begin/send/recv/set_* (and clear_filters) that returns an ERROR code.
        This adds the richer last_error tracking (and enables strerror) with *zero* change to the
        returned integer values, call signatures, or public API/behavior.
        (Design choice: private _ret keeps hot paths like recv() lean; consts from constants.py.)
        """
        self.last_error = code
        return code

    def reset(self):
        self.cs.value(0)
        self.spi.write(bytes([CMD.RESET]))
        self.cs.value(1)
        time.sleep_ms(10)

    def begin(self, bitrate: int = 500000, clock: int = 8000000, mode: int = MODE.NORMAL, one_shot: bool = False) -> int:
        self._original_mode = mode  # remember for check_and_recover() so it can restore the caller's intended mode (not always NORMAL)
        self._one_shot = bool(one_shot)  # store for recovery re-apply of OSM bit (additive, defaults preserve prior behavior)
        self.reset()
        self._write_register(REG.CANCTRL, MODE.CONFIG)

        key = (clock, bitrate)
        if key not in BITRATE:
            return self._ret(ERROR.WRONG_BITRATE)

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
        # Now delegated to _set_receive_all() (central, also zeros EID mask parts for ext).
        self._set_receive_all()

        # Write final mode (REQOP bits) + optional OSM (one shot) bit. OSM=0 by default for 100% prior retry behavior.
        # OSM set here (in/after CONFIG) so transmit attempts are single-shot when requested.
        ctrl_val = mode
        if self._one_shot:
            ctrl_val |= CANCTRL.OSM
        self._write_register(REG.CANCTRL, ctrl_val)

        if self._use_irq:
            # Enable RX0 and RX1 interrupts on the MCP2515 (use same bit defs from INTF for IE).
            # Must re-enable after every reset (begin and recovery do reset).
            # Clear any stale RXIFs and reset our pending flag.
            self._write_register(REG.CANINTE, INTF.RX0IF | INTF.RX1IF)
            self._modify_register(REG.CANINTF, INTF.RX0IF | INTF.RX1IF, 0)
            self._rx_pending = False

        if (self._read_register(REG.CANSTAT) & STAT.OPMOD) != mode:
            return self._ret(ERROR.FAILINIT)
        return self._ret(ERROR.OK)

    # ==================== STATUS ====================
    def get_status(self) -> dict:
        """Return richer status dict.
        Now includes TEC/REC (read from 0x1C/0x1D), more complete EFLG flag breakdowns
        (using the new EFLG consts for maintainability), and selected useful CANINTF flags.
        Existing keys (mode, bus_off, error_flags etc) remain exactly for compat with
        check_and_recover(), print_status callers, docs, examples.
        Additionally includes 'read_status' (from fast 0xA0) and 'rx_status' (from fast 0xB0)
        for performance monitoring -- these are additive only (no prior keys or semantics changed).
        """
        canstat = self._read_register(REG.CANSTAT)
        eflg = self._read_register(REG.EFLG)
        canintf = self._read_register(REG.CANINTF)
        tec = self._read_register(REG.TEC)
        rec = self._read_register(REG.REC)
        # Fast status cmds integrated here (cheap single-byte + read1 each; additive to dict)
        # (get_status integration per reqs)
        fast_status = self._read_status()
        rx_fast = self._rx_status()

        return {
            "mode": canstat & STAT.OPMOD,
            "last_interrupt": canstat & STAT.ICOD,
            "error_flags": eflg,
            "interrupt_flags": canintf,
            "tec": tec,
            "rec": rec,
            # Full EFLG bools (more complete than before; raw error_flags still available)
            "bus_off": bool(eflg & EFLG.TXBO),
            "rx_overflow": bool(eflg & (EFLG.RX0OVR | EFLG.RX1OVR)),
            "tx_error_passive": bool(eflg & EFLG.TXEP),
            "rx_error_passive": bool(eflg & EFLG.RXEP),
            "tx_warning": bool(eflg & EFLG.TXWAR),
            "rx_warning": bool(eflg & EFLG.RXWAR),
            "error_warning": bool(eflg & EFLG.EWARN),
            # Selected useful CANINTF flags (error-related; RX*IF are the main ones used by recv)
            "errif": bool(canintf & INTF.ERRIF),
            "merrf": bool(canintf & INTF.MERRF),
            # Fast status (new, from READ STATUS 0xA0 / RX STATUS 0xB0; use STAT.* / RXSTAT.* masks)
            "read_status": fast_status,
            "rx_status": rx_fast,
        }

    def print_status(self):
        """Print human-readable status with colors.
        Now shows richer data: TEC/REC counters + additional EFLG warnings + errif/merrf.
        Format/ colors (BOLD/CYAN header, YELLOW values) kept identical for consistency.
        Existing prints unchanged; new lines added before footer.
        """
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
        # Richer status additions (TEC/REC from dedicated regs; more EFLG + INTF flags)
        print(f"TEC (Tx Err Counter): {YELLOW}{status.get('tec', 0)}{RESET}")
        print(f"REC (Rx Err Counter): {YELLOW}{status.get('rec', 0)}{RESET}")
        print(f"TX Warning: {YELLOW}{status.get('tx_warning', False)}{RESET}")
        print(f"RX Warning: {YELLOW}{status.get('rx_warning', False)}{RESET}")
        print(f"Error Warning: {YELLOW}{status.get('error_warning', False)}{RESET}")
        print(f"ERRIF (Error Int): {YELLOW}{status.get('errif', False)}{RESET}")
        print(f"MERRF (Msg Err): {YELLOW}{status.get('merrf', False)}{RESET}")
        print(f"Error Flags: {YELLOW}{hex(status['error_flags'])}{RESET}")
        print(f"Interrupt Flags: {YELLOW}{hex(status['interrupt_flags'])}{RESET}")
        # Fast status helpers (READ STATUS 0xA0 / RX STATUS 0xB0) -- raw bytes; decode with STAT/RXSTAT masks
        print(f"Fast Read Status (0xA0): {YELLOW}{hex(status.get('read_status', 0))}{RESET}")
        print(f"Fast RX Status (0xB0): {YELLOW}{hex(status.get('rx_status', 0))}{RESET}")
        print(f"{BOLD}{CYAN}======================{RESET}")

    # Public fast status helpers (added for READ STATUS 0xA0 / RX STATUS 0xB0 support).
    # Return raw int (user applies STAT.xxx / RXSTAT.xxx masks from constants, or inspects bits).
    # These are the public API surface; thin wrappers over the _ versions.
    # Usage does not affect any other methods, return codes, or behavior (additive only).
    # Can be called anytime after __init__ (even pre-begin for low-level probe).
    def read_status(self) -> int:
        """Fast READ STATUS command (0xA0).
        Returns a byte with TXB0/1/2 pending (TXREQ), RX0/1 pending (RXIF), and TXnIF.
        Use masks from mcp2515.constants.STAT e.g.:
            s = can.read_status()
            if s & STAT.RX0IF: ...
            if not (s & STAT.TXB0REQ):  # TXB0 free
        Single SPI txn (cmd only + read1); faster than equivalent register reads.
        """
        return self._read_status()

    def rx_status(self) -> int:
        """Fast RX STATUS command (0xB0).
        Returns byte with info on which RX buffer has frame, filter hit (FILHIT), IDE (ext), RTR.
        Use masks from mcp2515.constants.RXSTAT.
        Complements recv(); does not consume/clear the message (recv still does CANINTF clear).
        """
        return self._rx_status()

    # ==================== DIRECT ERROR COUNTERS (additive for diagnostics/RE) ====================
    # These provide cheap direct access to TEC/REC (REG 0x1C/0x1D) without the full richer dict
    # from get_status(). They complement (do not replace) get_status/print_status which already
    # surface tec/rec (and were using the same _read_register calls). Safe pre/post begin.
    def get_tec(self) -> int:
        """Read Transmit Error Counter (TEC) directly. Returns int 0-255."""
        return self._read_register(REG.TEC)

    def get_rec(self) -> int:
        """Read Receive Error Counter (REC) directly. Returns int 0-255."""
        return self._read_register(REG.REC)

    def get_error_counters(self) -> tuple:
        """Return (tec, rec) as a tuple. Convenient combined accessor for both counters."""
        return (self._read_register(REG.TEC), self._read_register(REG.REC))

    # ==================== ABORT TX (additive for bench/RE control of pending transmits) ====================
    def abort_tx(self, txbn: int = None) -> int:
        """Request abort of one or all pending transmissions using ABTF (in TXBnCTRL) + safe TXREQ clear.
        Per MCP2515: writing ABTF requests/ flags abort of that buffer's pending tx; we also clear TXREQ.
        txbn=None: abort all 3 buffers (TXB0/1/2).
        txbn=0/1/2: abort specific buffer.
        Returns ERROR.OK on success, ERROR.INVALID_ARG for bad specific txbn.
        Safe anytime (pre-begin is no-op harmless; uses existing _modify_register).
        Does not touch hot paths (send/recv use TXREQ only).
        """
        if txbn is None:
            for i in range(3):
                # Set ABTF (per task) and clear TXREQ (safe) in one modify: mask both, data=ABTF only.
                self._modify_register(TXB.CTRL[i], TX.TXREQ | TX.ABTF, TX.ABTF)
            return self._ret(ERROR.OK)
        if txbn not in (0, 1, 2):
            return self._ret(ERROR.INVALID_ARG)
        self._modify_register(TXB.CTRL[txbn], TX.TXREQ | TX.ABTF, TX.ABTF)
        return self._ret(ERROR.OK)

    def check_and_recover(self) -> bool:
        status = self.get_status()
        if status["bus_off"]:
            # Handle recovery before begin() or without _last_cnf / _original_mode (e.g. direct call or error path)
            if self._last_cnf is None or self._original_mode is None:
                YELLOW = "\033[93m"
                RESET = "\033[0m"
                print(f"{YELLOW}[MCP2515] Bus-off detected but no prior begin()/config (_last_cnf or _original_mode missing); skipping recovery to avoid partial init.{RESET}")
                return False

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
            # (via helper so mask EIDs also cleared for clean/ext, and consistent with begin)
            self._set_receive_all()
            # Re-apply ORIGINAL mode from begin() (supports LISTENONLY, LOOPBACK, etc; was hardcoded NORMAL before)
            target_mode = self._original_mode
            ctrl_val = target_mode
            if getattr(self, '_one_shot', False):
                ctrl_val |= CANCTRL.OSM
            self._write_register(REG.CANCTRL, ctrl_val)

            if self._use_irq:
                # Re-enable chip RX interrupts + clear stale + reset flag after recovery reset (same as begin)
                self._write_register(REG.CANINTE, INTF.RX0IF | INTF.RX1IF)
                self._modify_register(REG.CANINTF, INTF.RX0IF | INTF.RX1IF, 0)
                self._rx_pending = False

            time.sleep_ms(50)
            # Re-verify the mode (like begin() does) after recovery using CANSTAT OPMOD mask (0xE0)
            if (self._read_register(REG.CANSTAT) & STAT.OPMOD) != target_mode:
                print(f"{YELLOW}[MCP2515] Warning: post-recovery mode verify failed (expected {hex(target_mode)}, got {hex(self._read_register(REG.CANSTAT) & STAT.OPMOD)}){RESET}")
            return True
        return False

    # ==================== SEND ====================
    def send(self, msg: CANMessage) -> int:
        self.check_and_recover()  # Auto-recover if needed
        # Fast READ STATUS (0xA0) to get all 3 TXREQ bits in ONE SPI txn (vs up to 3 _read_register calls).
        # TXB*REQ masks from STAT allow quick free-buffer scan; behavior identical (just faster poll).
        # (send integration for fast TXB free check per task reqs)
        fast_status = self._read_status()
        tx_req_masks = (STAT.TXB0REQ, STAT.TXB1REQ, STAT.TXB2REQ)
        for i in range(3):
            tx_req_mask = tx_req_masks[i]
            if (fast_status & tx_req_mask) == 0:
                can_id = msg.can_id
                if msg.extended:
                    # Write full 29-bit extended ID: SIDH/SIDL + EID8/EID0 (was missing EID8/EID0 before)
                    self._write_register(TXB.SIDH[i], (can_id >> 21) & 0xFF)
                    self._write_register(TXB.SIDL[i], ((can_id >> 13) & 0xE0) | 0x08 | ((can_id >> 16) & 0x03))
                    self._write_register(TXB.EID8[i], (can_id >> 8) & 0xFF)
                    self._write_register(TXB.EID0[i], can_id & 0xFF)
                else:
                    self._write_register(TXB.SIDH[i], (can_id >> 3) & 0xFF)
                    self._write_register(TXB.SIDL[i], (can_id & 0x07) << 5)

                # DLC: mask to 4 bits; set RTR bit (0x40) in DLC if remote frame. For RTR, len(data) is typically 0
                # (standard for remote) but respects non-zero len(data) if caller uses it to set DLC for requested length.
                dlc = len(msg.data) & 0x0F
                if msg.rtr:
                    dlc |= TX.RTR
                self._write_register(TXB.DLC[i], dlc)
                # Performance: burst write for the data bytes (D0 + 0..dlc-1) instead of up to 8 individual
                # _write_register calls. Uses single CS-low + 0x02 cmd + addr + sequential bytes.
                # Reduces SPI transactions, CS toggles, and bytes() allocations in the hot send path.
                # Only the caller's data[:8] is written (RTR typically empty); behavior identical to loop.
                # ID (SIDH/SIDL/EID*) and DLC remain single writes (small, conditional on ext/rtr).
                data_to_write = msg.data[:8]
                if data_to_write:
                    self._write_registers(TXB.D0[i], data_to_write)
                # (if len==0, e.g. RTR, the if skips; equivalent to 0 iterations of prior for-loop)

                self._modify_register(TXB.CTRL[i], TX.TXREQ, TX.TXREQ)
                return self._ret(ERROR.OK)
        return self._ret(ERROR.ALLTXBUSY)

    # ==================== RECEIVE ====================
    def recv(self):
        """Poll for received CAN frame.

        Uses CANINTF.RXnIF flags (the correct interrupt bits set by hardware on rx)
        instead of polling RXB.CTRL FILHIT (which is a post-reception status, not the
        trigger for "message present"). Clears via CANINTF modify, not CTRL.

        This was the main reason recv() returned NOMESSAGE even with traffic present.
        Debug hook: if self._debug_recv, dumps raw CANINTF + RXBCTRL on every call.
        RTR is extracted from DLC bit 6 (0x40) per MCP2515 RXBnDLC; dlc value masked to 0x0F for length.

        If use_irq was enabled, we first check/clear the _rx_pending flag set by the
        int_pin IRQ handler (falling edge). We still execute the full original polled
        CANINTF logic below (including the new check_and_recover) for message extraction,
        clearing, extended/RTR handling, and debug -- this keeps polled behavior as
        default/reliable path and preserves ALL existing behavior/debug/features.

        Optional pre-allocated rx_buffer support (passed to __init__):
        If self._rx_buffer is a writable buffer (e.g. bytearray) with len >= dlc, the
        payload is copied into _rx_buffer[:dlc] and CANMessage.data is a memoryview
        slice over it (no new bytes allocation for the data; reduces heap pressure).
        Otherwise (default None, or too-small buffer): exact prior behavior -- fresh
        bytes(data) alloc + CANMessage. Non-breaking; all callers, IRQ, filters,
        recovery, debug, ext/RTR paths unchanged.
        """
        self.check_and_recover()  # Auto-recover if needed (bus-off recovery now also from recv paths, not just send)

        if self._use_irq:
            if self._rx_pending:
                # IRQ signaled receive; clear flag so we don't re-process spuriously.
                # Actual frame drain still happens via the CANINTF check below (and debug etc preserved).
                self._rx_pending = False

        # Fast path: use READ STATUS (0xA0) for quick RX pending check (RX0IF/RX1IF in low bits == INTF values).
        # Avoids full register read (cmd+addr) in the hot recv() poll loop. Debug path still reads full
        # CANINTF (and RXBCTRLs) to preserve exact prior debug output + access to other INTF bits.
        # Integrated per HighPrio#1 (fast for non-debug; additive, no semantics change).
        fast_status = self._read_status()
        if self._debug_recv:
            canintf = self._read_register(REG.CANINTF)
            r0 = self._read_register(RXB.CTRL[0])
            r1 = self._read_register(RXB.CTRL[1])
            print(f"[MCP2515] recv poll: CANINTF=0x{canintf:02X} RXB0CTRL=0x{r0:02X} RXB1CTRL=0x{r1:02X}")
        else:
            canintf = fast_status & (INTF.RX0IF | INTF.RX1IF)

        rx0if = INTF.RX0IF
        rx1if = INTF.RX1IF
        for i in range(2):
            rxif = rx0if if i == 0 else rx1if
            if canintf & rxif:
                # Performance: burst read for the relevant SIDH..D7 registers (contiguous block)
                # instead of many individual _read_register calls. Single SPI txn (CS low + 0x03 + addr + read(13)).
                # Covers: SIDH[0],SIDL[1],EID8[2],EID0[3],DLC[4],D0[5]..D7[12]. Reduces latency/allocs in hot recv.
                # Values identical => ext-ID math, RTR extract, DLC clamp, data bytes all unchanged.
                # Debug hook (CANINTF + RXBCTRL reads) remains above and uses singles (as designed).
                buf = self._read_registers(RXB.SIDH[i], 13)
                sidh = buf[0]
                sidl = buf[1]

                if sidl & 0x08:
                    can_id = (sidh << 21) | ((sidl & 0xE0) << 13) | ((sidl & 0x03) << 16)
                    can_id |= (buf[2] << 8) | buf[3]
                    extended = True
                else:
                    can_id = (sidh << 3) | (sidl >> 5)
                    extended = False

                # Extract RTR from DLC (bit 6) and mask length to lower 4 bits (0x0F). Supports remote frames.
                dlc_reg = buf[4]
                rtr = bool(dlc_reg & TX.RTR)
                dlc = dlc_reg & 0x0F
                dlc = min(dlc, 8)
                data = buf[5:5 + dlc]  # slice of the (fixed 13B header buf from _read_registers; small unavoidable)

                self._modify_register(REG.CANINTF, rxif, 0x00)

                # Optional pre-alloc path (see __init__ rx_buffer): copy payload into user buffer if large enough.
                # Uses memoryview slice for .data so the *payload bytes themselves* are not newly allocated
                # on the heap for this recv (the header buf is still allocated once per frame for parsing).
                # Fallback to bytes(data) exactly as prior code when no buffer or insufficient size.
                # This is the only allocation site for received payload data; all other recv paths (IRQ flag,
                # check_and_recover, debug, filter state, ext/RTR math, INTF clear) are identical.
                if self._rx_buffer is not None and len(self._rx_buffer) >= dlc:
                    self._rx_buffer[:dlc] = data
                    payload = memoryview(self._rx_buffer)[:dlc]
                else:
                    payload = bytes(data)  # preserve 100% prior allocation behavior + return type

                return self._ret(ERROR.OK), CANMessage(can_id, payload, extended, rtr=rtr)

        return self._ret(ERROR.NOMESSAGE), None

    def wait_for_rx(self, timeout_ms: int = None) -> bool:
        """Block waiting for a CAN frame to become available via the IRQ mechanism (or chip status).

        Intended for use when int_pin was provided and use_irq=True in __init__.
        The IRQ handler (or direct CANINTF read) detects RX0IF/RX1IF without consuming the message.

        Uses time.ticks_ms / ticks_diff for timeout (monotonic, handles wrap).
        Small sleep in loop to yield to other MicroPython tasks.

        Returns True if RX is pending (call recv() immediately after to fetch the frame
        without another full poll delay), False if timeout (or no int_pin/irq configured).

        If IRQ not enabled but int_pin present, still works via direct status poll (fallback).
        Polled recv() remains fully functional and is the default for reliability/debugging.
        """
        start = time.ticks_ms()
        rx_mask = INTF.RX0IF | INTF.RX1IF
        while True:
            if self._use_irq and self._rx_pending:
                self._rx_pending = False
                return True
            # Also check chip directly: this catches the condition even if IRQ not (yet) fired
            # or for fallback when use_irq=False (but int_pin was given for future use).
            # Does NOT clear the flags -- recv() is responsible for consuming + clearing.
            # Use fast READ STATUS (0xA0) here for lower-overhead polling in wait loops (RX bits match mask).
            # (wait_for_rx fast poll integration)
            if self._read_status() & rx_mask:
                return True
            if timeout_ms is not None:
                if time.ticks_diff(time.ticks_ms(), start) >= timeout_ms:
                    return False
            time.sleep_ms(1)  # yield; 1ms is responsive yet cheap on embedded

    def set_mode(self, mode: int):
        self._write_register(REG.CANCTRL, mode)

    def set_normal_mode(self):
        self.set_mode(MODE.NORMAL)

    def set_loopback_mode(self):
        self.set_mode(MODE.LOOPBACK)

    def set_listenonly_mode(self):
        self.set_mode(MODE.LISTENONLY)

    # ==================== ONE SHOT MODE HELPERS (additive; default off = prior auto-retry behavior) ====================
    # OSM (One Shot Mode) in CANCTRL bit 3: when enabled, each TX attempt happens only once
    # (no retry on MLOA/arbitration loss or error). Perfect for advanced bench testing, diagnostics,
    # and vehicle reverse-engineering where you want explicit control over transmits (e.g. no floods).
    # - Use begin(..., one_shot=True) at init (stored for recovery).
    # - Or call these post-begin() (they use efficient _modify_register, update internal state).
    # - set_normal_tx_mode() is explicit clear (alias to set_one_shot_mode(False)).
    # - Fully additive: no changes to send(), existing mode setters, recovery (which now re-applies OSM if set), etc.
    # - CANSTAT verify in begin/recover unaffected (OSM not part of OPMOD 0xE0 mask).
    def set_one_shot_mode(self, enabled: bool = True):
        """Set One Shot Mode enabled=True (or False to disable).
        Updates CANCTRL.OSM via modify + tracks state for any future recovery.
        """
        mask = CANCTRL.OSM
        data = CANCTRL.OSM if enabled else 0
        self._modify_register(REG.CANCTRL, mask, data)
        self._one_shot = bool(enabled)

    def set_normal_tx_mode(self):
        """Disable one-shot (enable normal auto-retry TX). Convenience for set_one_shot_mode(False)."""
        self.set_one_shot_mode(False)

    def enable_debug_recv(self, enabled: bool = True):
        """Public helper to toggle raw recv debug (sets self._debug_recv).

        Call e.g. can.enable_debug_recv(True) before a listen loop to see
        CANINTF/RXBCTRL values on every poll. Useful for verifying frames
        reach the MCP2515 on the car (Volvo 250kbps etc). Turn off for normal use.
        """
        self._debug_recv = bool(enabled)

    def debug_can_receive(self, iterations: int = 50, delay_ms: int = 1):
        """Rapidly poll and print INTF/EFLG/RXB state (and TEC/REC) for diagnosing receive issues.

        Optional advanced debug helper, adapted from original project patterns
        (debug_can_receive style functions that were referenced in README as "see original").

        - Rapid loop of direct register reads (no change whatsoever to core recv(),
          send(), IRQ paths, filter logic, recovery, enable_debug_recv hook, etc.).
        - Prints raw + decoded for CANINTF (RX0IF/RX1IF), EFLG (incl bus_off), RXBnCTRLs, TEC/REC.
        - Paced by small sleep if delay_ms>0 (uses time.sleep_ms, already a dep of driver).
        - Integrates conceptually with enable_debug_recv: use together for max visibility
          (enable_debug_recv adds per-recv() poll dumps; this samples status rapidly even without frames).
        - Call as method or via top-level wrapper (see below).
        - Safe pre/post begin(); does not consume RX frames or modify any state.
        - Well documented; optional (import not required for normal use).

        Example usage:
            can.enable_debug_recv(True)
            debug_can_receive(can, iterations=50, delay_ms=1)  # top-level
            # or
            can.debug_can_receive(iterations=20, delay_ms=0)
        """
        print(f"[MCP2515] debug_can_receive: starting rapid poll (iterations={iterations}, delay_ms={delay_ms})")
        for i in range(max(1, int(iterations))):
            canintf = self._read_register(REG.CANINTF)
            eflg = self._read_register(REG.EFLG)
            r0 = self._read_register(RXB.CTRL[0])
            r1 = self._read_register(RXB.CTRL[1])
            tec = self._read_register(REG.TEC)
            rec = self._read_register(REG.REC)
            rx0if = bool(canintf & INTF.RX0IF)
            rx1if = bool(canintf & INTF.RX1IF)
            bus_off = bool(eflg & EFLG.TXBO)
            print(f"[debug_can_receive] iter={i:02d} CANINTF=0x{canintf:02X} (RX0IF={rx0if} RX1IF={rx1if}) "
                  f"EFLG=0x{eflg:02X} (bus_off={bus_off}) RXB0CTRL=0x{r0:02X} RXB1CTRL=0x{r1:02X} "
                  f"TEC={tec} REC={rec}")
            if delay_ms and delay_ms > 0:
                time.sleep_ms(delay_ms)
        print("[MCP2515] debug_can_receive: done.")

    def debug_dump_registers(self):
        """Extended raw register dump showing TEC/REC, full CNF1/CNF2/CNF3, CANCTRL etc.

        Optional advanced debug helper, adapted from original project register dump
        / dump_raw_can_status style helpers (as referenced for "more advanced debug patterns").

        Dumps more raw detail than print_status()/get_status() (which focus on decoded EFLG/INTF):
        includes the CNF registers (timing config), CANINTE, selected filter/mask/TX regs, etc.
        - Pure reads only; zero impact on core code paths, state, or any public APIs.
        - Complements enable_debug_recv and the status helpers.
        - Use for deep bring-up / when frames not appearing despite INTF set etc.

        Available as instance method or top-level debug_dump_registers(can).
        """
        print("\n=== MCP2515 EXTENDED RAW REGISTER DUMP (debug) ===")
        for name, addr in [
            ("CANCTRL", REG.CANCTRL),
            ("CANSTAT", REG.CANSTAT),
            ("CNF1", REG.CNF1),
            ("CNF2", REG.CNF2),
            ("CNF3", REG.CNF3),
            ("CANINTE", REG.CANINTE),
            ("CANINTF", REG.CANINTF),
            ("EFLG", REG.EFLG),
            ("TEC", REG.TEC),
            ("REC", REG.REC),
        ]:
            val = self._read_register(addr)
            print(f"  {name:10s} @0x{addr:02X} = 0x{val:02X}")
        for i in (0, 1):
            addr = RXB.CTRL[i]
            val = self._read_register(addr)
            print(f"  RXB{i}CTRL   @0x{addr:02X} = 0x{val:02X}")
        # sample masks/filters (SIDH of first groups) + TX
        for name, addr in [
            ("RXM0SIDH", REG.RXM0SIDH),
            ("RXM1SIDH", REG.RXM1SIDH),
            ("RXF0SIDH", REG.RXF0SIDH),
            ("RXF2SIDH", REG.RXF2SIDH),
        ]:
            val = self._read_register(addr)
            print(f"  {name:10s} @0x{addr:02X} = 0x{val:02X}")
        for i in range(3):
            addr = TXB.CTRL[i]
            val = self._read_register(addr)
            print(f"  TXB{i}CTRL   @0x{addr:02X} = 0x{val:02X}")
        print("--- cross-check via existing get_status() ---")
        try:
            st = self.get_status()
            print(f"  tec={st.get('tec')} rec={st.get('rec')} bus_off={st.get('bus_off')} "
                  f"error_flags=0x{st.get('error_flags',0):02X} interrupt_flags=0x{st.get('interrupt_flags',0):02X}")
        except Exception:
            print("  (get_status unavailable)")
        print("=== END RAW DUMP ===\n")

    def strerror(self, code: int = None) -> str:
        """Return human-readable string for an ERROR code (or self.last_error if code=None).
        Uses the ERROR_STR table from constants (added for this feature).
        Example:
            err = can.begin(123, 999999)  # bad
            print(can.strerror())  # or can.strerror(err)
        Safe and cheap; does not affect any existing paths.
        (Alias error_string also works if preferred in some ports.)
        """
        if code is None:
            code = self.last_error
        return ERROR_STR.get(code, f"Unknown error code {code}")

    # Back-compat alias (common in C drivers); both names documented.
    error_string = strerror

    # ==================== FILTER / MASK CONFIG (High Priority Item #2) ====================
    # These expose the FILTER.RXF / FILTER.RXM (now with EID support for ext) + RXB.CTRL RXM bits.
    # Default after begin() (and after bus-off recover) remains "receive all" (RXM=11, masks=0)
    # exactly as before -- unless the user explicitly calls set_* which switch to filter mode (RXM=00).
    # All changes are minimal, use consts, defensive arg checks returning INVALID_ARG, and reuse
    # the same ext-ID packing logic (and bit patterns) as the recent send/recv ext fixes.
    # clear_filters() is provided as the "helper to ... set receive mode" (restores promiscuous).
    # Methods are safe to call post-begin(); they write directly (regs are writable in normal mode).
    # No change to begin() signature/defaults or any recv/send/status/debug/irq/recover paths.

    def _set_receive_all(self):
        """Internal: configure both RX buffers for receive-all (promiscuous, ignore filters).
        Sets RXM1|RXM0 (+BUKT on 0) and explicitly zeros both masks (SID + EID parts).
        Used by begin() and check_and_recover() to preserve the original default behavior.
        """
        self._write_register(RXB.CTRL[0], RX.RXM1 | RX.RXM0 | RX.BUKT)
        self._write_register(RXB.CTRL[1], RX.RXM1 | RX.RXM0)
        # Zero masks (SIDH/SIDL as original + EID8/EID0 for completeness/ext support).
        # With RXM=11 these are ignored by hw, but explicit clean state is defensive.
        self._write_register(REG.RXM0SIDH, 0)
        self._write_register(REG.RXM0SIDL, 0)
        self._write_register(REG.RXM1SIDH, 0)
        self._write_register(REG.RXM1SIDL, 0)
        self._write_register(REG.RXM0EID8, 0)
        self._write_register(REG.RXM0EID0, 0)
        self._write_register(REG.RXM1EID8, 0)
        self._write_register(REG.RXM1EID0, 0)

    def _enable_filter_mode(self):
        """Internal: switch RXB0/RXB1 from receive-all (RXM=11) to filter/match mode (RXM=00).
        Preserves BUKT rollover on RXB0. Invoked by the public set_* APIs only.
        """
        self._write_register(RXB.CTRL[0], RX.BUKT)  # RXM1=0, RXM0=0 + BUKT
        self._write_register(RXB.CTRL[1], 0)         # RXM=00

    def set_acceptance_mask(self, idx: int, mask: int, extended: bool = False):
        """Set acceptance mask 0 or 1.

        idx: 0 or 1
        mask: bitmask of bits to compare (11-bit value for std, full 29-bit for ext)
        extended: if True, treat as 29-bit extended, set EXIDE mask bit so filter EXIDE must match.

        After this call, RX buffers are put into filter mode (RXM=00) so masks/filters are honored.
        (Default "receive all" behavior of begin() is unchanged until a set_ call is made.)
        Returns ERROR.OK or ERROR.INVALID_ARG.
        """
        if idx not in (0, 1):
            return self._ret(ERROR.INVALID_ARG)
        if extended:
            sidh = (mask >> 21) & 0xFF
            sidl = ((mask >> 13) & 0xE0) | 0x08 | ((mask >> 16) & 0x03)
            eid8 = (mask >> 8) & 0xFF
            eid0 = mask & 0xFF
        else:
            sidh = (mask >> 3) & 0xFF
            sidl = (mask & 0x07) << 5
            eid8 = 0
            eid0 = 0
        regs = FILTER.RXM[idx]
        self._write_register(regs[0], sidh)
        self._write_register(regs[1], sidl)
        self._write_register(regs[2], eid8)
        self._write_register(regs[3], eid0)
        self._enable_filter_mode()
        return self._ret(ERROR.OK)

    def set_filter(self, idx: int, can_id: int, mask_idx: int = 0, extended: bool = False):
        """Set one acceptance filter (0-5) to a specific CAN ID (std or ext).

        idx: 0..5  (0/1 use mask0; 2-5 use mask1 per hardware)
        can_id: the ID value to match (subject to the mask at mask_idx)
        mask_idx: 0 or 1 (documents association; must be 0 for idx<2, 1 for idx>=2, but we
                  only range-check here for API flexibility and default=0 usage on low filters)
        extended: pack 29-bit + set EXIDE in the filter.

        This (and/or set_acceptance_mask) causes a switch from default receive-all to
        hardware filtering. Unmatched frames are dropped by the MCP2515 (no recv() overhead).
        Returns ERROR.OK or ERROR.INVALID_ARG.
        Example (std): set_acceptance_mask(0, 0x7FF); set_filter(0, 0x123, mask_idx=0)
        """
        if not (0 <= idx <= 5):
            return self._ret(ERROR.INVALID_ARG)
        if mask_idx not in (0, 1):
            return self._ret(ERROR.INVALID_ARG)
        # mask_idx documents the governing mask; hardware fixed by filter idx, but we accept
        # the provided value (common usage will pass correct or rely on default=0 for first filters).
        if extended:
            sidh = (can_id >> 21) & 0xFF
            sidl = ((can_id >> 13) & 0xE0) | 0x08 | ((can_id >> 16) & 0x03)
            eid8 = (can_id >> 8) & 0xFF
            eid0 = can_id & 0xFF
        else:
            sidh = (can_id >> 3) & 0xFF
            sidl = (can_id & 0x07) << 5
            eid8 = 0
            eid0 = 0
        regs = FILTER.RXF[idx]
        self._write_register(regs[0], sidh)
        self._write_register(regs[1], sidl)
        self._write_register(regs[2], eid8)
        self._write_register(regs[3], eid0)
        self._enable_filter_mode()
        return self._ret(ERROR.OK)

    def clear_filters(self):
        """Restore default receive-all (promiscuous) mode.
        Mirrors the RX config that begin() establishes: RXM=11 + zeroed masks.
        Filters regs are left as-is (ignored under RXM=11). Useful to disable filtering.
        """
        self._set_receive_all()
        return self._ret(ERROR.OK)

    def close(self):
        """Public cleanup method for explicit use or by context manager.

        Resets the chip (via reset command) then sets SLEEP mode (safe/low-power state per MODE.SLEEP).
        Clears _last_cnf/_original_mode so stale recovery data isn't used without re-begin().
        Does not touch user SPI/cs/int_pin objects or remove irq handler (preserves use_irq for re-begin on same instance).

        Best-effort: swallows hardware errors during cleanup (e.g. at shutdown or with-block exception path)
        to avoid masking original exceptions.

        Safe before/after begin(), multiple calls ok.
        """
        try:
            self.reset()
            # Explicitly go to SLEEP (0x20) after reset (which leaves CONFIG). SLEEP chosen as safe idle/low-power;
            # CONFIG would also be valid but less "closed". Matches task guidance for safe state.
            self._write_register(REG.CANCTRL, MODE.SLEEP)
        except Exception:
            # Embedded driver robustness: close()/__exit__ must never raise (would replace with-body exc or
            # crash on interpreter shutdown). Other paths (begin/recover) assume working bus; close is special.
            pass
        self._last_cnf = None
        self._original_mode = None
        self._one_shot = False
        # _use_irq / _rx_pending / _debug_recv / pin.irq intentionally left as-is (setup in __init__ is for
        # object lifetime; begin() re-arms the *chip* side if _use_irq. This preserves all IRQ/filter/recover
        # re-use scenarios after close()).

    def __enter__(self):
        """Enter context manager. Returns self so 'with MCP2515(spi, cs) as can:' works.

        Does NOT auto-call begin() (optional/minimal per spec; user does 'can.begin(...)' inside the block
        or before entering). This supports both 'with MCP2515(...) as can: can.begin()' and pre-init patterns.
        """
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """Exit context manager: perform cleanup by calling close() (chip reset to SLEEP + state clear).

        Returns falsy (implicit None) so exceptions from the 'with' body are always propagated (standard
        context manager contract). Does not suppress.
        """
        self.close()


# ====================== TOP-LEVEL ADVANCED DEBUG HELPERS (optional, ported/adapted) ======================
# These provide the `debug_can_receive(can, iterations=50, delay_ms=1)` style functions
# referenced from the original parent project (and previously only mentioned via "see original"
# in the Debugging section). Implemented as thin wrappers over the instance methods (for
# single source of truth + docs) so that both `can.debug_xxx()` and top-level `debug_xxx(can)`
# work. They are 100% optional, add no deps, and change *nothing* in core paths:
# recv(), send(), begin(), IRQ (use_irq/wait_for_rx), filters (set_*/clear), recovery
# (check_and_recover), status (get/print), enable_debug_recv hook, close, etc. all preserved
# exactly. New helpers only do reads + prints for diagnosis.
#
# Recommended: use after can.begin(), often with enable_debug_recv(True) for combined visibility.
# See docstrings on the methods + updates to README and examples/basic.py .

def debug_can_receive(can, iterations: int = 50, delay_ms: int = 1):
    """Top-level convenience: debug_can_receive(can, iterations=50, delay_ms=1).

    Rapidly polls and prints INTF/EFLG/RXB (etc) state. See MCP2515.debug_can_receive
    for detailed docs, behavior, and examples.

    Does not break or alter any existing functionality.
    """
    if not isinstance(can, MCP2515):
        raise TypeError("debug_can_receive: first arg must be MCP2515 instance")
    can.debug_can_receive(iterations=iterations, delay_ms=delay_ms)


def debug_dump_registers(can):
    """Top-level convenience: debug_dump_registers(can).

    Extended raw register dump (TEC/REC + full CNF + more). See MCP2515.debug_dump_registers
    for detailed docs.

    Does not break or alter any existing functionality.
    """
    if not isinstance(can, MCP2515):
        raise TypeError("debug_dump_registers: first arg must be MCP2515 instance")
    can.debug_dump_registers()
