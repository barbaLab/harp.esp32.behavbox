# Load-cell localizer and calibration

The localizer combines four HX711 channels into total weight and a two-dimensional center of pressure on a 300 × 300 mm platform.

## Geometry

| HX711 data pin | Coordinate `(x, y)` mm |
| ---: | --- |
| GPIO15 | `(0, 300)` |
| GPIO16 | `(300, 300)` |
| GPIO17 | `(300, 0)` |
| GPIO18 | `(0, 0)` |

For positive channel weights `wᵢ`, position is the weighted mean of these corner coordinates and total weight is their sum. If total weight is below `LOCALIZER_MIN_WEIGHT`, the selected no-weight policy applies.

## Startup behavior

The checked-in reset path:

1. initializes and starts the four-channel group;
2. waits approximately three seconds;
3. tares using 50 samples;
4. waits approximately three seconds;
5. calibrates using a hard-coded 41.5 g mass divided equally among the four channels;
6. stops sampling unless the enable bit is already set.

This procedure runs before Harp initialization, so the device is unavailable to the host during it. \
Equal per-channel calibration assumes a correctly centered mass and mechanically symmetric platform. \
It will eventually be replaced by an explicit, operator-driven calibration workflow for reproducible hardware.

## Registers

| Address | Register | Wire value | Access | Reset default | Meaning |
| ---: | --- | --- | --- | --- | --- |
| 42 | `LOCALIZER_CONFIG` | U8 × 1 (1 byte) | R/W | `0x02` | Enable sampling, select event streams, and choose the no-weight policy. |
| 43 | `LOCALIZER_POSITION` | Float × 2 (8 bytes) | R | `[0.0, 0.0]` mm | Latest center of pressure, ordered `[x, y]`. |
| 44 | `LOCALIZER_WEIGHT` | Float × 1 (4 bytes) | R | `0.0` g | Latest sum of positive valid channel weights. |
| 45 | `LOCALIZER_MIN_WEIGHT` | Float × 1 (4 bytes) | R/W | `10.0` g | Minimum total weight accepted as a valid position. |
| 46 | `LOCALIZER_FILTER_ALPHA` | Float × 1 (4 bytes) | R/W | `1.0` | Requested center-of-pressure filter coefficient, from 0 to 1. |

Position and weight registers are read-only; writes return `WRITE_ERROR`. When
enabled in `LOCALIZER_CONFIG`, each successful center-of-pressure sample emits
the selected event or events on addresses 43 and 44. The configuration encoding
is shown in the [application register map](register-map.md#localizer-configuration-bits).

The minimum-weight policy controls samples below `LOCALIZER_MIN_WEIGHT`:

- Ignore suppresses the sample and its events.
- Hold last retains the previous valid position while reporting the current
  below-threshold total weight.
- Invalidate reports position `[-1.0, -1.0]` and the current total weight.

## Configuration

Set address 42 with bit 0 to start sampling. Bits 1 and 2 independently enable position and weight events. The default minimum valid total is 10 g. Alpha defaults to 1.0.

No-weight policies:

| Value | Policy | Intended behavior |
| ---: | --- | --- |
| 0 | Ignore | suppress invalid samples |
| 1 | Hold last | retain the last valid position |
| 2 | Invalidate | report an invalid position representation |
| 3 | Reserved | do not use |

ROI bit 3 is reserved by the map but has no implementation yet. \
The detailed configuration encoding is shown in the [application register map](register-map.md#localizer-configuration-bits).

## Current defects affecting use

- Calibration coefficients and supposedly non-volatile settings are not persisted by the core.

<!--
## Recommended calibration workflow


1. Warm the electronics and platform with no load.
2. Tare all channels over a documented sample count.
3. Apply a traceable mass near each corner and center in turn.
4. Fit and save an independent scale/offset per channel.
5. Verify total weight and position on held-out locations and masses.
6. Store calibration with a schema version, checksum, hardware identifier, and date.
7. Expose explicit Harp commands/status for calibration rather than blocking startup.

Report weight error and position error across the usable platform, not only at the calibration point.
-->
