"""
MCP2515 CAN Controller - Complete Constants
Professional, clean, and exhaustive.

Used by mcp2515/__init__.py for RX buffer config (RXM/BUKT), INTF polling in recv(),
bitrate tables, filter/mask config (RXF/RXM + EID for ext), etc. RXM=0b11 + BUKT config
+ correct INTF handling required for reliable frame receive on real vehicles (e.g. 250kbps Volvo).
The new set_acceptance_mask/set_filter use the FILTER consts (default remains receive-all).
"""

VERSION = "0.3.1"

from micropython import const

# ====================== REGISTER ADDRESSES ======================
class REG:
    # Main Control
    CANCTRL   = const(0x0F)
    CANSTAT   = const(0x0E)
    
    # Configuration Registers
    CNF1      = const(0x2A)
    CNF2      = const(0x29)
    CNF3      = const(0x28)
    
    # Interrupt Registers
    CANINTE   = const(0x2B)
    CANINTF   = const(0x2C)
    EFLG      = const(0x2D)

    # Error Counters (TEC/REC at 0x1C/0x1D per MCP2515 datasheet; exposed via get_status for richer status)
    TEC       = const(0x1C)   # Transmit Error Counter
    REC       = const(0x1D)   # Receive Error Counter
    
    # Receive Buffer 0
    RXB0CTRL  = const(0x60)
    RXB0SIDH  = const(0x61)
    RXB0SIDL  = const(0x62)
    RXB0EID8  = const(0x63)
    RXB0EID0  = const(0x64)
    RXB0DLC   = const(0x65)
    RXB0D0    = const(0x66)
    
    # Receive Buffer 1
    RXB1CTRL  = const(0x70)
    RXB1SIDH  = const(0x71)
    RXB1SIDL  = const(0x72)
    RXB1EID8  = const(0x73)
    RXB1EID0  = const(0x74)
    RXB1DLC   = const(0x75)
    RXB1D0    = const(0x76)
    
    # Transmit Buffer 0
    TXB0CTRL  = const(0x30)
    TXB0SIDH  = const(0x31)
    TXB0SIDL  = const(0x32)
    TXB0EID8  = const(0x33)
    TXB0EID0  = const(0x34)
    TXB0DLC   = const(0x35)
    TXB0D0    = const(0x36)
    
    # Transmit Buffer 1
    TXB1CTRL  = const(0x40)
    TXB1SIDH  = const(0x41)
    TXB1SIDL  = const(0x42)
    TXB1EID8  = const(0x43)
    TXB1EID0  = const(0x44)
    TXB1DLC   = const(0x45)
    TXB1D0    = const(0x46)
    
    # Transmit Buffer 2
    TXB2CTRL  = const(0x50)
    TXB2SIDH  = const(0x51)
    TXB2SIDL  = const(0x52)
    TXB2EID8  = const(0x53)
    TXB2EID0  = const(0x54)
    TXB2DLC   = const(0x55)
    TXB2D0    = const(0x56)
    
    # Acceptance Filters
    RXF0SIDH  = const(0x00)
    RXF0SIDL  = const(0x01)
    RXF0EID8  = const(0x02)
    RXF0EID0  = const(0x03)
    RXF1SIDH  = const(0x04)
    RXF1SIDL  = const(0x05)
    RXF1EID8  = const(0x06)
    RXF1EID0  = const(0x07)
    RXF2SIDH  = const(0x08)
    RXF2SIDL  = const(0x09)
    RXF2EID8  = const(0x0A)
    RXF2EID0  = const(0x0B)
    RXF3SIDH  = const(0x10)
    RXF3SIDL  = const(0x11)
    RXF3EID8  = const(0x12)
    RXF3EID0  = const(0x13)
    RXF4SIDH  = const(0x14)
    RXF4SIDL  = const(0x15)
    RXF4EID8  = const(0x16)
    RXF4EID0  = const(0x17)
    RXF5SIDH  = const(0x18)
    RXF5SIDL  = const(0x19)
    RXF5EID8  = const(0x1A)
    RXF5EID0  = const(0x1B)
    
    # Acceptance Masks
    RXM0SIDH  = const(0x20)
    RXM0SIDL  = const(0x21)
    RXM0EID8  = const(0x22)
    RXM0EID0  = const(0x23)
    RXM1SIDH  = const(0x24)
    RXM1SIDL  = const(0x25)
    RXM1EID8  = const(0x26)
    RXM1EID0  = const(0x27)


# ====================== CANCTRL MODES ======================
class MODE:
    NORMAL     = const(0x00)
    SLEEP      = const(0x20)
    LOOPBACK   = const(0x40)
    LISTENONLY = const(0x60)
    CONFIG     = const(0x80)


# ====================== CANCTRL BITS ======================
class CANCTRL:
    """CANCTRL register bits (REG.CANCTRL = 0x0F).
    REQOP (mode request) bits (7:5) are provided by MODE.* values (written to high bits).
    OSM (One Shot Mode, bit 3 = 0x08): when set, each transmit is attempted only once
    (no automatic retry on arbitration loss or bus error). Useful for bench testing,
    diagnostics, and certain vehicle reverse-engineering where retry behavior must be controlled.
    Additive only; default (OSM=0) preserves all prior retry behavior exactly.
    """
    OSM = const(0x08)  # One Shot Mode


# ====================== CANSTAT BITS ======================
class STAT:
    OPMOD  = const(0xE0)   # Operation mode mask
    ICOD   = const(0x0E)   # Interrupt code

    # --- Fast status command (READ STATUS 0xA0) return-value bit masks ---
    # These apply to the byte returned by MCP2515.read_status().
    # Low bits (RX0IF/RX1IF) match the values of INTF.RX0IF/RX1IF for direct use in recv()/wait_for_rx().
    # TXB*REQ allow fast detection of free TX buffers (avoids 3 separate TXB.CTRL reads in send()).
    # TX*IF are the CANINTF TX interrupt flags (remapped into this status byte by hardware).
    RX0IF   = const(0x01)
    RX1IF   = const(0x02)
    TXB0REQ = const(0x04)
    TXB1REQ = const(0x08)
    TXB2REQ = const(0x10)
    TX0IF   = const(0x20)
    TX1IF   = const(0x40)
    TX2IF   = const(0x80)


# ====================== SPI COMMANDS ======================
# Centralizes all MCP2515 SPI opcodes (used by driver for reset/r/w + new fast status).
# Existing hardcoded 0x02/0x03/0x05/0xC0 updated to use these (values identical; zero behavior change).
class CMD:
    RESET       = const(0xC0)
    READ        = const(0x03)
    WRITE       = const(0x02)
    BIT_MODIFY  = const(0x05)
    READ_STATUS = const(0xA0)  # fast status: RXIFs + TXREQs + TXIFs (single-byte cmd + read 1)
    RX_STATUS   = const(0xB0)  # fast RX info: which buf, filter hit, IDE, RTR (single-byte cmd + read 1)
    # Fast status consts (READ_STATUS 0xA0, RX_STATUS 0xB0) added per High Priority Item #1 for optimized polling.


# ====================== BITRATE CONFIGURATIONS ======================
# (CNF1, CNF2, CNF3) for common crystal frequencies
# Expanded for 4 MHz (cheap modules), 1 Mbps (where supported by >=8 TQ rule), more lower rates.
# Existing entries preserved verbatim for compatibility with prior usage / recent fixes.

BITRATE = {
    # 8 MHz Crystal
    (const(8000000), const(1000000)): (const(0x00), const(0x80), const(0x80)),  # 1Mbps (4 TQ; edge case per "e.g. for 8/16 MHz")
    (const(8000000), const(500000)):  (const(0x00), const(0x90), const(0x82)),
    (const(8000000), const(250000)):  (const(0x01), const(0xB1), const(0x85)),
    (const(8000000), const(125000)):  (const(0x03), const(0xB1), const(0x85)),
    (const(8000000), const(100000)):  (const(0x04), const(0xB1), const(0x85)),
    (const(8000000), const(50000)):   (const(0x09), const(0xB1), const(0x85)),
    (const(8000000), const(20000)):   (const(0x13), const(0xB1), const(0x85)),  # extra lower rate
    
    # 16 MHz Crystal
    (const(16000000), const(1000000)): (const(0x00), const(0xD0), const(0x82)),  # 1Mbps supported (exactly 8 TQ)
    (const(16000000), const(500000)):  (const(0x00), const(0xD0), const(0x82)),
    (const(16000000), const(250000)):  (const(0x01), const(0xF1), const(0x85)),
    (const(16000000), const(125000)):  (const(0x03), const(0xF1), const(0x85)),
    (const(16000000), const(100000)):  (const(0x04), const(0xF1), const(0x85)),
    (const(16000000), const(50000)):   (const(0x09), const(0xF1), const(0x85)),  # added lower
    (const(16000000), const(20000)):   (const(0x13), const(0xF1), const(0x85)),  # extra lower
    
    # 20 MHz Crystal
    (const(20000000), const(1000000)): (const(0x00), const(0x90), const(0x84)),  # 1Mbps (10 TQ, brp=0)
    (const(20000000), const(500000)):  (const(0x00), const(0xF0), const(0x86)),
    (const(20000000), const(250000)):  (const(0x01), const(0xFA), const(0x87)),
    (const(20000000), const(125000)):  (const(0x03), const(0xFA), const(0x87)),  # added (exact)
    (const(20000000), const(100000)):  (const(0x04), const(0xFA), const(0x87)),  # added (exact)
    (const(20000000), const(50000)):   (const(0x09), const(0xFA), const(0x87)),  # added (exact)
    (const(20000000), const(20000)):   (const(0x13), const(0xFA), const(0x87)),  # extra lower
    
    # 4 MHz Crystal (common on cheap modules)
    (const(4000000), const(500000)): (const(0x00), const(0x80), const(0x80)),  # 4 TQ (min possible; <8TQ but required for 500k@4M)
    (const(4000000), const(250000)): (const(0x00), const(0x90), const(0x82)),  # 8 TQ
    (const(4000000), const(125000)): (const(0x01), const(0xB1), const(0x85)),
    (const(4000000), const(100000)): (const(0x04), const(0xB1), const(0x85)),
    (const(4000000), const(50000)):  (const(0x09), const(0xB1), const(0x85)),
    (const(4000000), const(20000)):  (const(0x13), const(0xB1), const(0x85)),  # extra lower
}


def compute_cnf(clock: int, bitrate: int, sjw: int = 1, prop_seg: int = 1, ps1: int = 3, ps2: int = 3, sam: int = 0):
    """Compute (CNF1, CNF2, CNF3) values for given oscillator clock (Hz) and target bitrate (Hz).

    Allows expanding support or using custom rates/crystals without editing the table.
    Defaults reproduce the common 8 TQ / 62.5% configs used by several entries (e.g. 500k@8M).

    - sjw: Sync Jump Width in TQ (1-4)
    - prop_seg, ps1, ps2: segment lengths in TQ (prop 1-8, ps1 1-8, ps2 1-8; 1 allowed for 4TQ edge cases like 500k@4MHz / 1M@8MHz)
    - sam: 0=single sample point, 1=triple sampling (often for <=125k)

    Returns tuple of 3 ints suitable for writing to CNF1/2/3.
    Raises ValueError on invalid params or if the (clock, bitrate, segs) cannot achieve
    exact integer BRP (0-63) with total TQ 4-25 (4 allowed for edge cases like 500k@4MHz or 1M@8MHz).

    This helper can be used at runtime for one-off configs, or to populate BITRATE-like tables.
    Lookup in begin() continues to use the (now expanded) BITRATE dict for zero-calc speed.

    Examples:
        from mcp2515.constants import compute_cnf, BITRATE
        cnf = compute_cnf(4000000, 250000)  # -> (0x00, 0x90, 0x82)
        cnf = compute_cnf(16000000, 1000000, prop_seg=1, ps1=3, ps2=3)  # 1M @16M
    """
    if clock <= 0 or bitrate <= 0 or not (1 <= sjw <= 4):
        raise ValueError("clock, bitrate must be >0; sjw 1-4")
    if not (1 <= prop_seg <= 8 and 1 <= ps1 <= 8 and 1 <= ps2 <= 8):
        raise ValueError("prop_seg 1-8, ps1 1-8, ps2 1-8")
    total_tq = 1 + prop_seg + ps1 + ps2
    if not (4 <= total_tq <= 25):
        raise ValueError("total TQ (incl sync) must be 4-25 (4 for edge high-rate/low-osc cases)")
    if not (0 <= sam <= 1):
        raise ValueError("sam 0 or 1")

    denom = 2 * bitrate * total_tq
    if denom <= 0 or (clock % denom) != 0:
        raise ValueError(
            f"bitrate {bitrate} not exactly achievable with clock={clock}, "
            f"total_tq={total_tq} (BRP would be non-integer); "
            "adjust segments or use a precomputed BITRATE entry"
        )
    brp = (clock // denom) - 1
    if not (0 <= brp <= 63):
        raise ValueError("resulting BRP out of 0-63 range")

    cnf1 = ((sjw - 1) << 6) | brp
    cnf2 = (1 << 7) | (sam << 6) | ((ps1 - 1) << 3) | (prop_seg - 1)  # BTLMODE=1 for programmable PS2
    cnf3 = ((ps2 - 1) | 0x80)  # bit7 set to match existing table style (SOF/WAKFIL convention in copies)
    return (cnf1, cnf2, cnf3)


# ====================== ERROR CODES ======================
class ERROR:
    OK             = const(0)
    FAIL           = const(1)
    ALLTXBUSY      = const(2)
    FAILINIT       = const(3)
    NOMESSAGE      = const(4)
    OVERFLOW       = const(5)
    UNDERFLOW      = const(6)
    WRONG_BITRATE  = const(7)
    INVALID_ARG    = const(8)


# ====================== ERROR FLAGS (EFLG) ======================
class EFLG:
    """Error flags register (REG.EFLG = 0x2D).
    Used to expand get_status() / print_status() with more complete breakdown
    (in addition to the raw 'error_flags' and prior bools for bus_off etc).
    Matches datasheet bit positions; prior code's magic masks (0x20 etc) preserved for compat.
    """
    RX1OVR = const(0x80)  # Receive Buffer 1 Overflow
    RX0OVR = const(0x40)  # Receive Buffer 0 Overflow
    TXBO   = const(0x20)  # Bus-Off (key for check_and_recover via get_status()["bus_off"])
    TXEP   = const(0x10)  # Transmit Error-Passive
    RXEP   = const(0x08)  # Receive Error-Passive
    TXWAR  = const(0x04)  # Transmit Error Warning
    RXWAR  = const(0x02)  # Receive Error Warning
    EWARN  = const(0x01)  # Error Warning (TEC or REC >=96)


# ====================== ERROR STRINGS (for strerror() / error_string()) ======================
ERROR_STR = {
    ERROR.OK: "No error (OK)",
    ERROR.FAIL: "General failure",
    ERROR.ALLTXBUSY: "All TX buffers busy",
    ERROR.FAILINIT: "Failed to initialize MCP2515 (mode verify failed after begin)",
    ERROR.NOMESSAGE: "No message available",
    ERROR.OVERFLOW: "Overflow",
    ERROR.UNDERFLOW: "Underflow",
    ERROR.WRONG_BITRATE: "Wrong bitrate: (clock, bitrate) pair not found in BITRATE table (see constants or use compute_cnf)",
    ERROR.INVALID_ARG: "Invalid argument (bad index etc)",
}


# ====================== EXCEPTION HIERARCHY (lightweight; for optional richer use) ======================
class MCP2515Error(Exception):
    """Base exception for MCP2515 driver errors.

    IMPORTANT: all public methods that previously returned int ERROR codes (begin, send,
    recv, set_acceptance_*, set_filter, clear_filters) CONTINUE TO DO SO UNCHANGED.
    This preserves 100% API/behavior/speed for existing callers that do e.g. `if err == ERROR.OK:`.
    last_error is *also* set on those paths; strerror() gives text.

    These exceptions + .from_code() let advanced users optionally do:
        err = can.send(msg)
        if err != ERROR.OK:
            raise MCP2515Error.from_code(err)
    or wrap in try/except MCP2515Error.
    Subclasses provided for common cases (BusOff, WrongBitrate, etc).
    """
    @classmethod
    def from_code(cls, code: int, msg: str = None):
        """Map an ERROR code to a specific exception instance (or base)."""
        if code == ERROR.WRONG_BITRATE:
            return WrongBitrateError(msg or ERROR_STR.get(code))
        if code == ERROR.FAILINIT:
            return InitError(msg or ERROR_STR.get(code))
        if code == ERROR.ALLTXBUSY:
            return AllTxBusyError(msg or ERROR_STR.get(code))
        if code == ERROR.NOMESSAGE:
            return NoMessageError(msg or ERROR_STR.get(code))
        return cls(msg or ERROR_STR.get(code, f"Unknown MCP2515 error code {code}"))


class BusOffError(MCP2515Error):
    """Bus-off condition (EFLG.TXBO). Recovery handled by check_and_recover()."""
    pass


class WrongBitrateError(MCP2515Error):
    """Unsupported (clock, bitrate) in begin() -> ERROR.WRONG_BITRATE."""
    pass


class InitError(MCP2515Error):
    """Init/mode-verify failure from begin() -> ERROR.FAILINIT."""
    pass


class AllTxBusyError(MCP2515Error):
    """No free TX buffer from send() -> ERROR.ALLTXBUSY."""
    pass


class NoMessageError(MCP2515Error):
    """Normal non-blocking 'no frame' from recv() -> ERROR.NOMESSAGE."""
    pass


# ====================== TX BUFFER ======================
class TXB:
    CTRL = [REG.TXB0CTRL, REG.TXB1CTRL, REG.TXB2CTRL]
    SIDH = [REG.TXB0SIDH, REG.TXB1SIDH, REG.TXB2SIDH]
    SIDL = [REG.TXB0SIDL, REG.TXB1SIDL, REG.TXB2SIDL]
    EID8 = [REG.TXB0EID8, REG.TXB1EID8, REG.TXB2EID8]
    EID0 = [REG.TXB0EID0, REG.TXB1EID0, REG.TXB2EID0]
    DLC  = [REG.TXB0DLC,  REG.TXB1DLC,  REG.TXB2DLC]
    D0   = [REG.TXB0D0,   REG.TXB1D0,   REG.TXB2D0]


# ====================== RX BUFFER ======================
class RXB:
    CTRL = [REG.RXB0CTRL, REG.RXB1CTRL]
    SIDH = [REG.RXB0SIDH, REG.RXB1SIDH]
    SIDL = [REG.RXB0SIDL, REG.RXB1SIDL]
    EID8 = [REG.RXB0EID8, REG.RXB1EID8]
    EID0 = [REG.RXB0EID0, REG.RXB1EID0]
    DLC  = [REG.RXB0DLC,  REG.RXB1DLC]
    D0   = [REG.RXB0D0,   REG.RXB1D0]


# ====================== INTERRUPT FLAGS (CANINTF) ======================
class INTF:
    """Interrupt flags (REG.CANINTF = 0x2C).
    Use RX0IF/RX1IF for recv() polling and clearing (NOT the RXBnCTRL FILHIT bits).
    """
    RX0IF = const(0x01)
    RX1IF = const(0x02)
    TX0IF = const(0x04)
    TX1IF = const(0x08)
    TX2IF = const(0x10)
    ERRIF = const(0x20)
    WAKIF = const(0x40)
    MERRF = const(0x80)


# ====================== TX BUFFER CONTROL BITS ======================
class TX:
    TXREQ = const(0x08)   # Transmission request
    TXERR = const(0x10)   # Transmission error
    MLOA  = const(0x20)   # Message lost arbitration
    ABTF  = const(0x40)   # Abort transmission flag
    RTR   = const(0x40)   # Remote frame request (TXRTR/RXRTR bit in TXBnDLC / RXBnDLC)


# ====================== RX BUFFER CONTROL BITS ======================
class RX:
    """RXBnCTRL bits (REG.RXB0CTRL=0x60, RXB1CTRL=0x70).
    For begin(): set RXM1|RXM0 (0x60) to receive any std/ext msg (masks/filters off).
    Combine with BUKT on RXB0 for rollover. FILHIT is status after rx; do not poll it for "msg ready".
    To use filters: set RXM1=RXM0=0 (see set_acceptance_* methods).
    """
    RXM0  = const(0x20)   # Receive mode bit 0
    RXM1  = const(0x40)   # Receive mode bit 1
    RXRTR = const(0x08)   # Remote transmission request
    BUKT  = const(0x04)   # Rollover enable
    FILHIT = const(0x01)  # Filter hit


# ====================== FILTER / MASK ======================
class FILTER:
    """RXF[0..5] and RXM[0..1] map to (SIDH, SIDL, EID8, EID0) register addresses.
    Use with MCP2515.set_acceptance_mask() / set_filter(). Supports std (11-bit) and
    extended (29-bit) via the 'extended' param (sets/clears EXIDE bit at SIDL[3]).
    Filters 0-1 governed by mask0; 2-5 by mask1 (per MCP2515 hardware).
    """
    RXF = [
        (REG.RXF0SIDH, REG.RXF0SIDL, REG.RXF0EID8, REG.RXF0EID0),
        (REG.RXF1SIDH, REG.RXF1SIDL, REG.RXF1EID8, REG.RXF1EID0),
        (REG.RXF2SIDH, REG.RXF2SIDL, REG.RXF2EID8, REG.RXF2EID0),
        (REG.RXF3SIDH, REG.RXF3SIDL, REG.RXF3EID8, REG.RXF3EID0),
        (REG.RXF4SIDH, REG.RXF4SIDL, REG.RXF4EID8, REG.RXF4EID0),
        (REG.RXF5SIDH, REG.RXF5SIDL, REG.RXF5EID8, REG.RXF5EID0),
    ]
    
    RXM = [
        (REG.RXM0SIDH, REG.RXM0SIDL, REG.RXM0EID8, REG.RXM0EID0),
        (REG.RXM1SIDH, REG.RXM1SIDL, REG.RXM1EID8, REG.RXM1EID0),
    ]


# ====================== RX STATUS FAST CMD RETURN BITS ======================
class RXSTAT:
    """Bit masks for the byte returned by rx_status() (MCP2515 RX STATUS cmd 0xB0).
    Provides info on which RX buffer, filter that hit (FILHIT), and msg type (RTR/IDE/ext)
    in a single fast SPI transaction (cmd 0xB0 + read 1 byte; no address).
    Bits are per the MCP2515 datasheet response for this instruction.
    Additive; use e.g. rs = can.rx_status(); buf = 'RXB0' if rs & RXSTAT.RXB0 else ...
    """
    # RX buffer indicators (set for the buffer that has the pending RX frame)
    RXB0    = const(0x40)
    RXB1    = const(0x80)
    # Filter hit bits (0-5); typically low 3 bits encode the filter index that matched
    FILHIT0 = const(0x01)
    FILHIT1 = const(0x02)
    FILHIT2 = const(0x04)
    # Frame attributes (from RXBnDLC / SIDL)
    RTR     = const(0x08)  # remote transmission request frame
    IDE     = const(0x10)  # extended (29-bit) ID frame
