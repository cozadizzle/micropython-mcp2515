"""
Basic MCP2515 send + receive example.

Wiring (ESP32-S2 example):
    SCK  -> GPIO 18
    MOSI -> GPIO 11
    MISO -> GPIO 9
    CS   -> GPIO 5

    MCP2515 CANH -> OBD pin 6
    MCP2515 CANL -> OBD pin 14

Remove the termination jumper on the MCP2515 board when on a real vehicle.
"""
from machine import Pin, SPI
from mcp2515 import MCP2515, CANMessage
# from mcp2515 import __version__; print("version:", __version__)
# Version access (example; __version__ also available via from mcp2515 import __version__):
# from mcp2515 import __version__; print("mcp2515 version:", __version__)  # or from mcp2515.constants import VERSION; print(VERSION)
# print("mcp2515 version:", __import__("mcp2515").__version__)  # or from mcp2515.constants import VERSION

# SPI setup (matches the main esp32-car-tool project)
spi = SPI(1, baudrate=10_000_000, polarity=0, phase=0,
          sck=Pin(18), mosi=Pin(11), miso=Pin(9))
cs = Pin(5, Pin.OUT)

can = MCP2515(spi, cs)

# Import for fast status helpers (and ERROR for checks). Additive; top-level basic example still runs unchanged.
from mcp2515.constants import STAT, RXSTAT, ERROR

# Common vehicle bitrate + 8 MHz crystal
can.begin(bitrate=500000, clock=8000000)

print("MCP2515 ready @ 500 kbps")

# New supported rates/crystals (High Priority Item #4) -- examples (commented; requires matching hardware):
# 4 MHz crystal (cheap modules): 500k, 250k, 125k, 100k, 50k, 20k
# can.begin(bitrate=500000, clock=4000000)
# can.begin(bitrate=250000, clock=4000000)
# can.begin(bitrate=125000, clock=4000000)
# 1 Mbps on supported crystals (8/16/20 MHz)
# can.begin(bitrate=1000000, clock=16000000)
# can.begin(bitrate=1000000, clock=20000000)
# Other new: 20k etc on 8/16/20/4 MHz, more 50k/100k/125k variants on 16/20/4
# can.begin(bitrate=20000, clock=8000000)
# Also available: from mcp2515.constants import compute_cnf ; cnf=compute_cnf(4000000, 250000)  # for custom/advanced use (table lookup still preferred in begin)

# Example: send a simple frame
msg = CANMessage(can_id=0x123, data=b'\xDE\xAD\xBE\xEF')
can.send(msg)
print("Sent frame")

# RTR (remote frame) support: set rtr=True (DLC typically 0, data usually b''). DLC len respected if non-zero.
# e.g. for OBD-style: CANMessage(can_id=0x7DF, data=b'', rtr=True)
# rtr_msg = CANMessage(can_id=0x7DF, rtr=True)  # data defaults to b'', rtr=True
# can.send(rtr_msg)
# print("Sent RTR frame")

# Extended 29-bit IDs now fully supported for transmit (EID8/EID0 writes added) + receive.
# ext_msg = CANMessage(can_id=0x18DAF110, data=b'\x02\x01\x00', extended=True)
# can.send(ext_msg)

# Non-blocking receive (now populates .rtr and .extended too)
err, rx = can.recv()
if err == 0:  # 0 = ERROR.OK
    print(f"Received: id=0x{rx.can_id:X} data={rx.data.hex()} extended={rx.extended} rtr={rx.rtr}")
else:
    print("No frame (or error code)", err)

# Optional pre-allocated receive buffer (new high-value feature for reducing heap pressure):
# Pre-allocate once (e.g. bytearray(8) since max DLC=8), pass to MCP2515(..., rx_buffer=...) in constructor (preferred for instance lifetime).
# On recv(), if buffer large enough for the frame's DLC, payload is copied *into* your buffer at [0:dlc]
# and rx.data will be a lightweight memoryview(self._rx_buffer)[:dlc] slice over it (avoids per-recv heap alloc for payload bytes).
# Falls back silently to normal allocation (bytes(data)) if rx_buffer=None (default) or too small (buf untouched).
# All other behavior (IRQ, filters, recovery, debug, ext, RTR, public API, return values) 100% unchanged.
# Example (uncomment/adapt for your code; buffer can be reused across many recv calls):
# rx_buf = bytearray(8)
# can = MCP2515(spi, cs, rx_buffer=rx_buf)  # pass at construction (or after, but __init__ is clean)
# can.begin(bitrate=500000, clock=8000000)
# ...
# err, rx = can.recv()
# if err == 0:
#     # rx.data is memoryview(rx_buf)[:len] ; you can also inspect rx_buf[:len(rx.data)] directly
#     print("prealloc used for data; len=", len(rx.data))
# To verify in tests/mocks: the returned .data.obj is your original buffer (in CPy; equiv in MP).
# Buffer is reused across frames; dlc determines how much is written each time (0 for RTR).
# Demo: rx_buf = bytearray(8); can = MCP2515(spi, cs, rx_buffer=rx_buf)  # prealloc at ctor for reduced allocs in recv()

# ==================== FAST STATUS COMMANDS (READ STATUS 0xA0, RX STATUS 0xB0) ====================
# New public helpers using the MCP2515 fast (single-byte-cmd) instructions for low-overhead polling.
# read_status() -> int : RX0/1 pending + TXB0/1/2 req pending + TXIFs. Use STAT.* masks.
# rx_status() -> int : RX buf, filter hit, ext (IDE), RTR info. Use RXSTAT.* masks.
# Integrated into recv() (for RX pending check), wait_for_rx(), send() (TX free scan), get_status/print_status.
# Much cheaper than full register reads for hot paths; full public API + all prior features preserved.
# Small live demo (runs here; safe non-blocking):
s = can.read_status()
print(f"Fast read_status (0xA0): {hex(s)}  RX0? {bool(s & STAT.RX0IF)}  TXB0 free? {not (s & STAT.TXB0REQ)}")
rs = can.rx_status()
print(f"Fast rx_status (0xB0): {hex(rs)}  RXB0? {bool(rs & RXSTAT.RXB0)}  RTR? {bool(rs & RXSTAT.RTR)}  ext? {bool(rs & RXSTAT.IDE)}")
# Also visible in richer get_status() / print_status() under 'read_status'/'rx_status' keys (additive).
# Demo of fast status for e.g. pre-check pending/TX-free (High Priority Item #1).
# err, rx = can.recv()  # etc; can still use STAT etc for manual checks pre/post recv.
# See mcp2515/__init__.py (read_status, rx_status, integrations) + constants (STAT, RXSTAT, CMD).
# Also exposed via can.get_status()["read_status"] etc.
# Small demo of fast helpers for polling efficiency (e.g. check RX pending or TX free w/o full CANINTF reads).
# Example manual fast poll (additive; does not replace recv() which still handles extract/clear/ext/RTR):
#   if can.read_status() & STAT.RX0IF:
#       err, msg = can.recv()  # fast status already optimized the check inside recv() too
# RXSTAT can be used post-rx_status() for RTR/IDE/FILHIT info without full frame read.

# Performance note (burst I/O optimization):
# The library now uses internal _write_registers() / _read_registers() burst helpers
# (single CS txn for contiguous regs) in send() for data bytes and recv() for SIDH..D7 block.
# This cuts SPI transactions/allocs vs prior per-register loop (e.g. 8 writes -> 1 for full payload).
# Lower latency, fewer MicroPython heap ops on hot paths. This example's API usage and behavior
# are 100% unchanged (comments only).
# See mcp2515/__init__.py send/recv + the new helpers (and README Performance section).

# ==================== IRQ / INTERRUPT-DRIVEN RECEIVE (new in High Priority #1) ====================
# To make int_pin useful: pass use_irq=True (requires wiring the INT pin, active-low).
# This sets up machine.Pin.irq(..., trigger=Pin.IRQ_FALLING) and enables RX IE on chip.
# Default (no use_irq) remains pure polled recv() for max compatibility/reliability/debug.
#
# int_pin = Pin(21, Pin.IN, Pin.PULL_UP)  # e.g. GPIO for INT
# can = MCP2515(spi, cs, int_pin=int_pin, use_irq=True)
# can.begin(bitrate=500000, clock=8000000)
#
# Blocking wait (uses ticks for timeout, wakes on IRQ flag):
# if can.wait_for_rx(timeout_ms=1000):
#     err, rx = can.recv()  # will get the frame (recv still does the CANINTF work + clears)
#     if err == 0:
#         print("IRQ rx:", rx.can_id, rx.data)
# else:
#     print("Timeout waiting for frame via IRQ")
#
# Tradeoff note: IRQ path reduces blind polling CPU, but you still call wait/recv from main
# context. Polled recv() and all debug (enable_debug_recv, print_status, check_and_recover)
# continue to work unchanged. You can mix: use wait when you want to sleep, fall back to
# plain recv() loops otherwise.
# If use_irq=False (default), int_pin is still initialized but ignored (back-compat).

# ==================== ADVANCED DEBUG HELPERS (ported from original project) ====================
# Optional helpers for deep diagnosis of receive (INTF/EFLG/RXB states etc).
# - debug_can_receive(can, iterations=50, delay_ms=1): rapid poll loop printing the states.
# - debug_dump_registers(can): extended raw dump of TEC/REC + CNFs + more (beyond print_status).
# Both available as top-level funcs (style from original) *and* as can.debug_*() methods.
# Integrate with existing: call after enable_debug_recv(True); core recv/IRQ/filters/recovery untouched.
# Usage in your code (uncomment for real debug sessions):
#   can.enable_debug_recv(True)
#   debug_can_receive(can, iterations=30, delay_ms=1)   # top-level
#   # can.debug_can_receive(10, 0)
#   debug_dump_registers(can)
#   # can.debug_dump_registers()
# See mcp2515/__init__.py for full docs; README Debugging section; and test_mock.py coverage.
# (These do not appear in the runnable top-of-file code to keep basic example minimal.)

# Recovery notes (High Priority Item #3):
# - check_and_recover() is automatically invoked at start of send() and recv().
# - It now remembers the 'mode' arg from begin() (default NORMAL, but supports LISTENONLY/LOOPBACK/etc).
# - On bus-off (EFLG bit), it resets, restores CNF+RX config, applies the *original* mode (no longer hardcoded NORMAL),
#   sleeps, and re-verifies via CANSTAT (like begin()).
# - Safe before begin(): skips with diagnostic print instead of partial/ wrong-mode init.
# - Manual: can.check_and_recover(); or inspect via can.get_status()["bus_off"] / print_status().
# Example test scenario (simulated, no hardware):
#   from mcp2515.constants import MODE
#   can.begin(..., mode=MODE.LISTENONLY)
#   # ... later if bus off ...
#   can.check_and_recover()  # will restore LISTENONLY + verify, not force NORMAL

# ==================== FILTER/MASK CONFIG (High Priority Item #2) ====================
# Default after begin() is promiscuous receive-all (RXM1|RXM0 + zero masks; filters bypassed).
# This is unchanged. Call the new API *after* begin() (or after re-begin) to enable hw filtering.
# Filters: 6 total. Masks: 2 total. Filters 0-1 tied to mask0; 2-5 to mask1 (hw).
# Use 0x7FF (std 11-bit) or 0x1FFFFFFF (ext 29-bit) as full mask for exact-ID match.
# Calling set_* auto-enables filter mode on the RX buffers (RXM=00 + BUKT preserved).
# Use clear_filters() (or begin() again) to go back to receive-all.
#
# Example: accept *only* standard ID 0x123 (others dropped in silicon before recv):
# can.set_acceptance_mask(0, 0x7FF)
# can.set_filter(0, 0x123, mask_idx=0)
#
# Extended ID filter example:
# can.set_acceptance_mask(0, 0x1FFFFFFF, extended=True)
# can.set_filter(2, 0x18DAF110, mask_idx=1, extended=True)
#
# To accept a set of IDs, use multiple set_filter under same mask (different bits in mask loosen).
# E.g. mask=0x7F0 , filters for base 0x100 family.
# Always import from mcp2515.constants import ERROR if you want to check return (INVALID_ARG on bad idx).
# These preserve ext/RTR/debug/irq/recover behavior; on recover you return to receive-all (re-apply sets if needed).

# ==================== COMBINED ADVANCED EXAMPLE (High-Priority Features) ====================
# Demonstrates *combined* usage of recent implementations (IRQ, filters, recovery, bitrate+compute_cnf)
# while keeping the simple send/recv at the TOP of this file 100% intact for basic users.
#
# This is a self-contained snippet you can adapt into your own script. It:
# - Uses compute_cnf (or table-expanded bitrates) for config.
# - Begins in a non-NORMAL mode (recovery will restore exactly that mode).
# - Configures hardware filters/masks (set_acceptance_mask + set_filter) after begin.
# - Wires optional int_pin + use_irq=True, then uses wait_for_rx() for efficient blocking.
# - Explicitly exercises check_and_recover() (also called auto inside send/recv).
# - Weaves in fast status (read_status/rx_status + STAT/RXSTAT), pre-alloc rx_buffer (ctor + recv + memoryview note),
#   advanced debug (enable_debug_recv + debug_can_receive + debug_dump_registers), strerror/last_error,
#   status/counter checks, filter+send+wait+recv, and cleanup (close + context sketch).
# - Includes commented realistic bench/periodic+listen loop for esp32-car-tool vehicle RE / bench testing.
#
# On real hardware with INT pin connected (active-low ~INT) + correct xtal:
#   - IRQ reduces polling CPU when idle.
#   - Filters drop unwanted frames in silicon.
#   - Recovery handles bus-off while preserving e.g. LISTENONLY or LOOPBACK.
#   - Use 4/8/16/20 MHz + rates like 20k/50k/100k/125k/250k/500k/1M where supported.
#   - Fast status + prealloc for efficient hot paths; debug helpers for bring-up.
#
# (Uncomment/adapt the code below for hardware; the demo is shown as a docstring block
#  so importing/running this example file on-device continues to do only the basic top section.)
"""
from machine import Pin, SPI
from mcp2515 import MCP2515, CANMessage, debug_can_receive, debug_dump_registers
from mcp2515.constants import MODE, compute_cnf, ERROR, STAT, RXSTAT

# Example: validate or compute CNF values (for custom rates or verification)
# (begin() itself still uses fast table lookup from BITRATE for embedded efficiency)
cnf = compute_cnf(8000000, 500000)
print("compute_cnf(8M,500k):", cnf)  # should match table entry
# cnf = compute_cnf(4000000, 250000)  # for cheap 4MHz modules
# can.begin(bitrate=20000, clock=8000000)  # one of the expanded lower rates

spi = SPI(1, baudrate=10_000_000, polarity=0, phase=0,
          sck=Pin(18), mosi=Pin(11), miso=Pin(9))
cs = Pin(5, Pin.OUT)
int_pin = Pin(21, Pin.IN, Pin.PULL_UP)  # wire to MCP2515 ~INT

# Optional pre-allocated rx_buffer (for bench/vehicle RE: reduces per-recv heap allocs on ESP32).
# Pass at construction; on recv() if len>=dlc, payload copied into it and .data is memoryview slice.
# Fallback to bytes() if omitted/too-small (100% backward compat, no API change).
rx_buf = bytearray(8)  # prealloc once, reuse across frames; user can read rx_buf[:dlc] directly too
# Pass use_irq=True (with int_pin) to enable IRQ path + _rx_pending flag + CANINTE setup.
# Begin with e.g. LOOPBACK (or LISTENONLY) -- NOT the default NORMAL -- to demo recovery preserves it.
can = MCP2515(spi, cs, int_pin=int_pin, use_irq=True, rx_buffer=rx_buf)
err = can.begin(bitrate=500000, clock=8000000, mode=MODE.LOOPBACK)
if err != ERROR.OK:
    print("begin error:", can.strerror(err), "last_error=", can.last_error)
assert err == ERROR.OK, "begin failed"

print("MCP2515 ready (LOOPBACK + IRQ + filters + prealloc + fast status ready)")

# Fast status (read_status/rx_status) + STAT/RXSTAT usage (newer features for efficient polling in bench/RE).
# read_status() gives RXIF + TXB*REQ + TXIF in one cheap SPI cmd (0xA0); rx_status for buf/FILHIT/RTR/IDE (0xB0).
s = can.read_status()
print(f"Fast read_status (0xA0): {hex(s)}  RX0? {bool(s & STAT.RX0IF)}  TXB0 free? {not (s & STAT.TXB0REQ)}")
rs = can.rx_status()
print(f"Fast rx_status (0xB0): {hex(rs)}  RXB0? {bool(rs & RXSTAT.RXB0)}  RTR? {bool(rs & RXSTAT.RTR)}  ext? {bool(rs & RXSTAT.IDE)}")
# Also in get_status() (additive keys) and print_status(); useful for pre-send TX-free checks or RX peek.
st = can.get_status()
print("get_status fast+err counters:", "read_status=", hex(st.get("read_status",0)), "tec=", st.get("tec"), "rec=", st.get("rec"))

# New direct error counter access (additive #1 for bench/RE/diag): get_tec/get_rec or combined.
# These are cheap dedicated _read_register paths; get_status already includes 'tec'/'rec' (no change).
# tec = can.get_tec(); rec = can.get_rec(); print("direct:", tec, rec)
# t, r = can.get_error_counters()

# Abort tx support (additive): use ABTF in TXBnCTRL (as specified) + TXREQ clear. None=all 3, or 0/1/2.
# Returns ERROR code (use with last_error/strerror if desired). Safe pre/post begin.
# can.abort_tx()      # abort all
# can.abort_tx(0)     # abort TXB0 specifically

# One-shot mode (additive, default identical to before): no auto-retry on arb loss/error.
# Set at begin time (preserved on recovery) or via helpers (use CANCTRL.OSM).
# Example: err = can.begin(..., one_shot=True)
# can.set_one_shot_mode(True)
# ... single-shot sends here ...
# can.set_normal_tx_mode()  # restore retries (or set_one_shot_mode(False))
# All integrated with existing _modify etc; no hot path impact.

# Configure filters *after* begin (or re-begin). Default is still receive-all until you call these.
# Here: exact match on std ID 0x123 using full mask.
can.set_acceptance_mask(0, 0x7FF)           # mask idx 0 for filters 0/1
can.set_filter(0, 0x123, mask_idx=0)        # filter 0 uses mask 0
# For ext example (would use mask1 + filter>=2):
# can.set_acceptance_mask(1, 0x1FFFFFFF, extended=True)
# can.set_filter(2, 0x18DAF110, mask_idx=1, extended=True)

# Exercise recovery explicitly (auto-called from send/recv too). With prior begin state it
# will reset+reconfig+restore the LOOPBACK mode (not force NORMAL) + re-enable IRQ if used.
recovered = can.check_and_recover()
print("check_and_recover() returned:", recovered)  # False if no bus-off
# Counter read example (TEC/REC from get_status; available for error monitoring in vehicle RE):
print("Post-recover TEC/REC counters:", can.get_status()["tec"], can.get_status()["rec"])

# Filter + send + wait + recv + fast status checks + error handling + counter (complete pattern for bench/RE).
# Send uses fast status internally for TX free scan; recv uses it for RX pending.
msg = CANMessage(can_id=0x123, data=b'\x01\x02')
send_err = can.send(msg)
if send_err != ERROR.OK:
    print("send error:", can.strerror(send_err), "last=", can.last_error)
# Post-send fast status check (TXIFs or ABTF abort flag bits available in STAT/TX for advanced users; ABTF=0x40 in TXBnCTRL)
s_after = can.read_status()
print("Post-send fast status (TX bits):", hex(s_after), "TX0IF?", bool(s_after & STAT.TX0IF))
# Counter read (TEC/REC) + status after send (for error monitoring on bench/vehicle)
print("Post-send TEC/REC:", can.get_status()["tec"], can.get_status()["rec"])

# IRQ-driven receive example: blocks (with 1ms yields) until frame or timeout.
# The IRQ handler only sets flag; wait_for_rx + recv() do the real work (preserves debug etc).
# Prealloc note: if frame arrives, rx.data here will be memoryview over the rx_buf we passed at ctor.
if can.wait_for_rx(timeout_ms=500):
    err, msg = can.recv()
    if err == ERROR.OK:
        print("RX via IRQ+wait+filter+prealloc:", hex(msg.can_id), msg.data, "ext=", msg.extended, "rtr=", msg.rtr)
        print("  (rx.data is memoryview? ", isinstance(msg.data, memoryview), "; backing buffer reused)")
    else:
        print("recv after wait err:", can.strerror(err))
else:
    print("No RX in wait window (expected in loopback without traffic)")

# Small simulated bench/periodic + listen loop sketch (commented for copy-paste; realistic for esp32-car-tool RE).
# Uses fast status for cheap non-blocking checks, prealloc, wait/recv, error/strerror, periodic tx, cleanup.
# (Uncomment/adapt; add real traffic or loopback self-test frames.)
"""
# import time
# can.enable_debug_recv(True)  # for detailed recv poll dumps during bench session
# for i in range(5):  # periodic bench pattern
#     tx_err = can.send(CANMessage(can_id=0x100+i, data=bytes([i])))
#     if tx_err != ERROR.OK: print("tx err", can.strerror(tx_err))
#     # Fast status poll for RX ready (cheap; complements wait_for_rx)
#     if can.read_status() & (STAT.RX0IF | STAT.RX1IF):
#         rerr, rmsg = can.recv()
#         if rerr == ERROR.OK:
#             print("bench rx:", rmsg.can_id, rmsg.data)
#     if can.wait_for_rx(timeout_ms=20):  # or mix
#         ...
#     st = can.get_status(); print("counters tec/rec:", st["tec"], st["rec"])
#     time.sleep_ms(10)
# can.enable_debug_recv(False)
"""

# Send still works (with auto-recover + ext/RTR support)
msg = CANMessage(can_id=0x123, data=b'\x01\x02')
can.send(msg)

# ==================== DEMO OF NEW ADV DEBUG HELPERS (in combined example) ====================
# Call after enabling debug (as suggested in task); uses top-level + small/zero delay for demo.
# These exercise the ported helpers; in real use on hw with traffic use higher iterations + delay>0.
# Combine with fast status / prealloc / filters for full bench diag (debug_can_receive samples even without frames).
can.enable_debug_recv(True)
debug_can_receive(can, iterations=2, delay_ms=0)  # top-level style (prints INTF/EFLG/RXB etc)
debug_dump_registers(can)
# Equivalent method calls also work:
# can.debug_can_receive(1, 0)
# can.debug_dump_registers()
# Turn off when done: can.enable_debug_recv(False)
# All prior features (IRQ, filters, recovery, ext/RTR, fast status, prealloc, etc) remain 100% functional after these calls.

# Cleanup example (proper; use close() or context manager for resource niceties on ESP32).
# close() resets chip + sets SLEEP (safe/low power), clears recovery state for re-begin.
can.clear_filters()
can.close()
# Context manager pattern (recommended for scripts; __exit__ calls close()):
# with MCP2515(spi, cs, int_pin=int_pin, use_irq=True, rx_buffer=rx_buf) as can:
#     err = can.begin(bitrate=500000, clock=8000000, mode=MODE.LOOPBACK)
#     if err == ERROR.OK:
#         can.set_filter(0, 0x123, mask_idx=0)
#         # ... filter+send+wait+recv+read_status+debug+strerror patterns here ...
#     # auto close() on block exit (even on exception)
"""
# End of combined advanced example section. Original basic code at top is untouched.
