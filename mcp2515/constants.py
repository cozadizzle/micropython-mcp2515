"""
MCP2515 CAN Controller - Complete Constants
Professional, clean, and exhaustive.

Used by mcp2515/__init__.py for RX buffer config (RXM/BUKT), INTF polling in recv(),
bitrate tables, etc. RXM=0b11 + BUKT config + correct INTF handling required for reliable
frame receive on real vehicles (e.g. 250kbps Volvo).
"""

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
    RXF1SIDH  = const(0x04)
    RXF1SIDL  = const(0x05)
    RXF2SIDH  = const(0x08)
    RXF2SIDL  = const(0x09)
    RXF3SIDH  = const(0x10)
    RXF3SIDL  = const(0x11)
    RXF4SIDH  = const(0x14)
    RXF4SIDL  = const(0x15)
    RXF5SIDH  = const(0x18)
    RXF5SIDL  = const(0x19)
    
    # Acceptance Masks
    RXM0SIDH  = const(0x20)
    RXM0SIDL  = const(0x21)
    RXM1SIDH  = const(0x24)
    RXM1SIDL  = const(0x25)


# ====================== CANCTRL MODES ======================
class MODE:
    NORMAL     = const(0x00)
    SLEEP      = const(0x20)
    LOOPBACK   = const(0x40)
    LISTENONLY = const(0x60)
    CONFIG     = const(0x80)


# ====================== CANSTAT BITS ======================
class STAT:
    OPMOD  = const(0xE0)   # Operation mode mask
    ICOD   = const(0x0E)   # Interrupt code


# ====================== BITRATE CONFIGURATIONS ======================
# (CNF1, CNF2, CNF3) for common crystal frequencies

BITRATE = {
    # 8 MHz Crystal
    (8000000, 500000):  (0x00, 0x90, 0x82),
    (8000000, 250000):  (0x01, 0xB1, 0x85),
    (8000000, 125000):  (0x03, 0xB1, 0x85),
    (8000000, 100000):  (0x04, 0xB1, 0x85),
    (8000000, 50000):   (0x09, 0xB1, 0x85),
    
    # 16 MHz Crystal
    (16000000, 500000): (0x00, 0xD0, 0x82),
    (16000000, 250000): (0x01, 0xF1, 0x85),
    (16000000, 125000): (0x03, 0xF1, 0x85),
    (16000000, 100000): (0x04, 0xF1, 0x85),
    
    # 20 MHz Crystal
    (20000000, 500000): (0x00, 0xF0, 0x86),
    (20000000, 250000): (0x01, 0xFA, 0x87),
}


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


# ====================== RX BUFFER CONTROL BITS ======================
class RX:
    """RXBnCTRL bits (REG.RXB0CTRL=0x60, RXB1CTRL=0x70).
    For begin(): set RXM1|RXM0 (0x60) to receive any std/ext msg (masks/filters off).
    Combine with BUKT on RXB0 for rollover. FILHIT is status after rx; do not poll it for "msg ready".
    """
    RXM0  = const(0x20)   # Receive mode bit 0
    RXM1  = const(0x40)   # Receive mode bit 1
    RXRTR = const(0x08)   # Remote transmission request
    BUKT  = const(0x04)   # Rollover enable
    FILHIT = const(0x01)  # Filter hit


# ====================== FILTER / MASK ======================
class FILTER:
    RXF = [
        (REG.RXF0SIDH, REG.RXF0SIDL),
        (REG.RXF1SIDH, REG.RXF1SIDL),
        (REG.RXF2SIDH, REG.RXF2SIDL),
        (REG.RXF3SIDH, REG.RXF3SIDL),
        (REG.RXF4SIDH, REG.RXF4SIDL),
        (REG.RXF5SIDH, REG.RXF5SIDL),
    ]
    
    RXM = [
        (REG.RXM0SIDH, REG.RXM0SIDL),
        (REG.RXM1SIDH, REG.RXM1SIDL),
    ]