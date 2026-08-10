# Application register map

All application addresses are offsets from the ESP32 core boundary of 36.

| Address | Register | Type / count | Access | Reset default | Events / behavior |
| ---: | --- | --- | --- | --- | --- |
| 36 | `STATUS_LED_MODE` | U8 × 1 | R/W | Off | mode change |
| 37 | `STATUS_LED_R` | U8 × 1 | R/W | `0x11` | applied immediately only in On/Auto mode |
| 38 | `STATUS_LED_G` | U8 × 1 | R/W | `0x55` | applied immediately only in On/Auto mode |
| 39 | `STATUS_LED_B` | U8 × 1 | R/W | `0x77` | applied immediately only in On/Auto mode |
| 40 | `DOOR_POSITION` | Float × 1 | R/W | 0% | event on motion completion |
| 41 | `DOOR_SPEED` | Float × 1 | R/W | 50 mm/s | affects subsequent motion |
| 42 | `LOCALIZER_CONFIG` | U8 × 1 | R/W | `0x02` | position stream requested, localizer disabled |
| 43 | `LOCALIZER_POSITION` | Float × 2 | R | current | optional event `[x, y]` in mm |
| 44 | `LOCALIZER_WEIGHT` | Float × 1 | R | current | optional event in grams |
| 45 | `LOCALIZER_MIN_WEIGHT` | Float × 1 | R/W | 10 g | current write handler defect; see below |
| 46 | `LOCALIZER_FILTER_ALPHA` | Float × 1 | R/W | 1.0 | current write/filter defect; see below |

## Status LED modes

| Value | Mode | Behavior |
| ---: | --- | --- |
| 0 | Off | LED off |
| 1 | On | steady configured RGB color |
| 2 | Auto | application-controlled steady color |
| 3 | Blink | configured color with a 500 ms default cadence |
| 4 | Fault | fault indication with a 150 ms cadence |

RGB writes update register storage while the LED is off, but the driver applies them immediately only when the current mode is On or Auto.
The RGB registers have no effect when the build selects the mono LED driver.

## Door semantics

`DOOR_POSITION` accepts 0–100%. The corresponding configured mechanical travel is 0–90 mm. `DOOR_SPEED` is in mm/s. Motion is updated every 10 ms and completion produces a Harp event on address 40.

Each write payload is one 32-bit float (four bytes). The position register stores the last accepted target, not measured position feedback. A successful move emits a Harp `EVENT` on address 40 after the target is reached; the event payload is the stored target percentage. Writing a target while a move is active is currently acknowledged but ignored, so hosts should wait for that completion event before issuing another target.

The speed handler accepts non-negative values. Internally, the servo controller substitutes 1 degree/s when the requested speed is zero, so zero does not stop motion and should not be used as a pause command.

## Localizer configuration bits

```mermaid
---
displayMode: compact
---
gantt
    title R_LOCALIZER_CONFIG (address 42, bits 7–0)
    dateFormat X
    axisFormat %L

    section Bit
    7 :config_bit7, 0, 1
    6 :config_bit6, after config_bit7, 2
    5 :config_bit5, after config_bit6, 3
    4 :config_bit4, after config_bit5, 4
    3 :config_bit3, after config_bit4, 5
    2 :config_bit2, after config_bit3, 6
    1 :config_bit1, after config_bit2, 7
    0 :config_bit0, after config_bit1, 8

    section Field
    RESERVED[7-6]             :config_reserved       , 0, 2
    NO_WEIGHT_POLICY[5-4]     :config_no_weight      , after config_reserved        , 4
    ROI_ENABLE                :config_roi            , after config_no_weight       , 5
    STREAM_WEIGHT             :config_stream_weight  , after config_roi             , 6
    STREAM_POSITION           :config_stream_position, after config_stream_weight   , 7
    ENABLE                    :config_enable         , after config_stream_position , 8

    section Default
    0                         :config_default_reserved, 0, 2
    IGNORE (00)               :config_default_no_weight, after config_default_reserved, 4
    0                         :config_default_roi, after config_default_no_weight, 5
    0                         :config_default_stream_weight, after config_default_roi, 6
    1                         :config_default_stream_position, after config_default_stream_weight, 7
    0                         :config_default_enable, after config_default_stream_position, 8
```

| Bit(s) | Meaning |
| --- | --- |
| 0 | localizer enabled |
| 1 | stream position events |
| 2 | stream weight events |
| 3 | ROI mode requested; not implemented |
| 4–5 | no-weight policy: 0 ignore, 1 hold last, 2 invalidate, 3 reserved |
| 6–7 | reserved; write as zero |

The reset value is `0x02`: position streaming is selected, but enable is clear.
The localizer therefore stops after startup calibration until the host sets bit
0. For example, write `0x03` to enable position events or `0x07` to enable both
position and weight events. The no-weight policy encodings are `0x00` (ignore),
`0x10` (hold last), `0x20` (invalidate), and `0x30` (reserved).

## Current implementation notes

- Application descriptors marked non-volatile are not saved by the current core yet. Every app register returns to its reset/default behavior after reboot.
