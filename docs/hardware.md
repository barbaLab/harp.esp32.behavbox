# Hardware

## Pin assignment

| Function | Peripheral | GPIO | Notes |
| --- | --- | ---: | --- |
| Status RGB LED | RMT/NeoPixel | 48 | configurable; default in module Kconfig |
| Door servo | LEDC PWM | 14 | 50 Hz, nominal 500–2500 µs |
| Load-cell clock | HX711 shared SCK | 3 | shared by four converters |
| Load cell 1 data | HX711 DOUT | 15 | platform corner `(0, 300)` |
| Load cell 2 data | HX711 DOUT | 16 | platform corner `(300, 300)` |
| Load cell 3 data | HX711 DOUT | 17 | platform corner `(300, 0)` |
| Load cell 4 data | HX711 DOUT | 18 | platform corner `(0, 0)` |
| Harp sync receive | UART1 RX | 4 | 100 kbit/s synchronization bus |
| Harp sync transmit | UART1 TX | 5 | generator enabled by default |
| Harp host | USB OTG | native USB pins | TinyUSB CDC |

Confirm your ESP32-S3 devboard actually exposes these pins and that GPIO48 drives the intended addressable LED. The one used for development is [ESP32-S3-DevKitC-1](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-devkitc-1/index.html) with usbC ports.

## Status LED registers

| Address | Register | Wire value | Reset default | Effect |
| ---: | --- | --- | --- | --- |
| 36 | `STATUS_LED_MODE` | U8, read/write | `0` (Off) | Selects Off, On, Auto, Blink, or Fault mode. |
| 37 | `STATUS_LED_R` | U8, read/write | `0x11` | Red component of the requested RGB color. |
| 38 | `STATUS_LED_G` | U8, read/write | `0x55` | Green component of the requested RGB color. |
| 39 | `STATUS_LED_B` | U8, read/write | `0x77` | Blue component of the requested RGB color. |

`STATUS_LED_MODE` accepts `0` Off, `1` On, `2` Auto, `3` Blink, and `4`
Fault. Other values return `WRITE_ERROR`. Blink uses a 500 ms period and Fault
uses 150 ms; neither period is exposed as an application register.

Each color register carries one byte in the range 0–255. A color write updates
all three components in the driver only while the current mode is On or Auto.
The RGB registers have no effect when the build selects the mono LED driver.

## Door mechanics

The firmware assumes:

| Parameter | Value |
| --- | ---: |
| Servo angular range | 0–180° |
| PWM pulse range | 500–2500 µs |
| Gear diameter | 30.8 mm |
| Commanded travel | 0–90 mm |
| Host position range | 0–100% |
| Default speed | 50 mm/s |

The 90 mm travel corresponds to approximately 167.4° with the configured gear. Verify hard stops, direction, linkage, and safe travel before powering the servo. A host write received while the door is moving is acknowledged but ignored by the current firmware.

### Door registers

| Address | Register | Wire value | Reset default | Effect |
| ---: | --- | --- | --- | --- |
| 40 | `DOOR_POSITION` | Float × 1, read/write | `0.0` % | Commands a target from 0% to 100%. |
| 41 | `DOOR_SPEED` | Float × 1, read/write | `50.0` mm/s | Sets the speed used by subsequent position commands. |

Each write payload is a float (four bytes). The position register stores the last accepted target, not measured position feedback (often unavailable in servos). A successful move emits a Harp `EVENT` on address 40 after the target is reached;
the event payload is the stored target percentage. Writing a target while a move is active is currently acknowledged but ignored, so hosts should wait for that completion event before issuing another target.

The speed handler accepts non-negative values. Internally, the servo controller substitutes 1 degree/s when the requested speed is zero, so zero does not stop motion and should not be used as a pause command.

### Door mechanism

The door consists of two sliding halves that move in opposite directions, both geared to the same gear. The total combined travel is approximately 90 mm (each half traverses ~45 mm) over about 167° of gear rotation. Host percentage maps linearly: 0% is fully closed and 100% is fully open.

## Load-cell layout

The coordinate origin is the lower-left corner of a 300 × 300 mm platform. The center of pressure is a positive-weight weighted average of the four configured corner coordinates.

Channel order is part of the position model. Reversing physical channels will rotate or mirror the reported location even if total weight remains plausible.

