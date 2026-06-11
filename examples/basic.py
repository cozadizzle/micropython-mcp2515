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

# SPI setup (matches the main esp32-car-tool project)
spi = SPI(1, baudrate=10_000_000, polarity=0, phase=0,
          sck=Pin(18), mosi=Pin(11), miso=Pin(9))
cs = Pin(5, Pin.OUT)

can = MCP2515(spi, cs)

# Common vehicle bitrate + 8 MHz crystal
can.begin(bitrate=500000, clock=8000000)

print("MCP2515 ready @ 500 kbps")

# Example: send a simple frame
msg = CANMessage(can_id=0x123, data=b'\xDE\xAD\xBE\xEF')
can.send(msg)
print("Sent frame")

# Non-blocking receive
err, rx = can.recv()
if err == 0:  # 0 = ERROR.OK
    print(f"Received: id=0x{rx.can_id:03X} data={rx.data.hex()}")
else:
    print("No frame (or error code)", err)
