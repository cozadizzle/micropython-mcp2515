# micropython-mcp2515

A clean, well-tested MicroPython driver for the **MCP2515** CAN controller over SPI.

Designed for ESP32 (including ESP32-S2) but should work on any MicroPython port with `machine.SPI` and `machine.Pin`.

## Features

- Full send + receive support
- Multiple bitrates (including 250 kbps and 500 kbps common in vehicles)
- 8 MHz and other crystal support
- Proper RX buffer configuration for reliable reception (RXM + BUKT)
- Status / error reporting
- Optional interrupt pin support
- Debug helpers for diagnosing "why am I not seeing frames?"
- Small and dependency-free

## Installation

### Recommended (MicroPython mip)

```bash
mip install github:cozadizzle/micropython-mcp2515
```

### Manual

Copy the `mcp2515/` folder into your project so you can do:

```python
from mcp2515 import MCP2515
```

## Wiring (ESP32-S2 example)

| MCP2515 | ESP32 GPIO | Notes                  |
|---------|------------|------------------------|
| SCK     | 18         | SPI clock              |
| MOSI    | 11         | SPI data out           |
| MISO    | 9          | SPI data in            |
| CS      | 5          | Chip select (active low) |
| CANH    | -          | To OBD pin 6           |
| CANL    | -          | To OBD pin 14          |

**SPI bus**: `SPI(1)`

**Important**:
- Remove the 120Ω termination jumper on the MCP2515 module when using it on a real vehicle (the car provides termination).
- Use a proper CAN transceiver on the MCP2515 board (SN65HVD230 or equivalent recommended).

## Basic Usage

```python
from machine import Pin, SPI
from mcp2515 import MCP2515, CANMessage

spi = SPI(1, baudrate=10_000_000, polarity=0, phase=0,
          sck=Pin(18), mosi=Pin(11), miso=Pin(9))
cs = Pin(5, Pin.OUT)

can = MCP2515(spi, cs)

# 500 kbps with 8 MHz crystal (common on vehicles)
can.begin(bitrate=500000, clock=8000000)

# Send a frame
msg = CANMessage(can_id=0x123, data=b'\x01\x02\x03')
can.send(msg)

# Receive (non-blocking)
err, msg = can.recv()
if err == 0:  # ERROR.OK
    print(msg.can_id, msg.data)
```

## Optional Interrupt Pin

The driver supports an optional `int_pin`:

```python
int_pin = Pin(21, Pin.IN, Pin.PULL_UP)
can = MCP2515(spi, cs, int_pin=int_pin)
```

Note: Current receive is still polled (very reliable and easy to debug). The pin is available for future interrupt-driven extensions.

## Bitrates

Common vehicle rates:
- 500000 (most cars, including many Honda powertrains)
- 250000 (some older vehicles, e.g. certain Volvos)

Pass the correct `clock` for your MCP2515 crystal (usually 8000000).

## Debugging Receive Issues

The driver includes helpers that were extremely useful during vehicle development:

```python
can.print_status()
# or
from mcp2515.constants import ERROR
err, msg = can.recv()
```

See the original project for more advanced debug patterns (`debug_can_receive`, register dumps, etc.).

## License

MIT

## Credits

Extracted from the [esp32-car-tool](https://github.com/cozadizzle/esp32-car-tool) project (a portable vehicle diagnostic / reverse engineering tool).
