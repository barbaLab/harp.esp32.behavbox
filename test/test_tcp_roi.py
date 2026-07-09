from __future__ import annotations

import argparse
import os
import time
from typing import Any

from harp.protocol import device
from harp.protocol import device
from harp.tcp.device import Device as TcpDevice
from harp.protocol import OperationMode
from harp.protocol.device import TimeoutStrategy


ROI_SLOT_COUNT = 16

# Localizer register layout on this branch.
DEFAULT_LOCALIZER_CONFIG_REG = 43
DEFAULT_LOCALIZER_POSITION_REG = 44
DEFAULT_ROI_BASE = 48

ROI_ENABLE_REL = 0
ROI_AX_REL = 1
ROI_AY_REL = 2
ROI_BX_REL = 3
ROI_BY_REL = 4
ROI_CX_REL = 5
ROI_CY_REL = 6
ROI_DWELL_MS_REL = 7
ROI_STATE_REL = 8
ROI_EVENT_REL = 9

LOCALIZER_CONFIG_ENABLE_MASK = 0x01
LOCALIZER_CONFIG_STREAM_POSITION_MASK = 1 << 1
LOCALIZER_CONFIG_STREAM_WEIGHT_MASK = 1 << 2
LOCALIZER_CONFIG_ENABLE_ROI_MASK = 1 << 3

ROI_EVENT_ENTER = 0
ROI_EVENT_EXIT = 1
ROI_EVENT_DWELL = 2


def _default_port() -> str:
    if os.name == "posix":
        return "/dev/ttyACM0"
    return "COM5"


def _read_u8(device: TcpDevice, register: int) -> int:
    reply = device.read_u8(register)
    if reply is None:
        raise RuntimeError(f"No reply reading register {register}")
    payload = reply.payload
    if isinstance(payload, list):
        return int(payload[0]) & 0xFF
    return int(payload) & 0xFF


def _write_u8(device: TcpDevice, register: int, value: int) -> None:
    device.write_u8(register, int(value) & 0xFF)


def _read_u16(device: TcpDevice, register: int) -> int:
    reply = device.read_u16(register)
    if reply is None:
        raise RuntimeError(f"No reply reading register {register}")
    payload = reply.payload
    if isinstance(payload, list):
        return int(payload[0]) & 0xFFFF
    return int(payload) & 0xFFFF


def _write_u16(device: TcpDevice, register: int, value: int) -> None:
    device.write_u16(register, int(value) & 0xFFFF)


def _read_f32x16(device: TcpDevice, register: int) -> list[float]:
    reply = device.read_float(register)
    if reply is None:
        raise RuntimeError(f"No reply reading register {register}")
    payload = reply.payload
    if isinstance(payload, list):
        result = [float(v) for v in payload]
        result.extend([0.0] * (ROI_SLOT_COUNT - len(result)))
        return result[:ROI_SLOT_COUNT]
    return [float(payload)] + [0.0] * (ROI_SLOT_COUNT - 1)


def _write_f32x16(device: TcpDevice, register: int, values: list[float]) -> None:
    if len(values) != ROI_SLOT_COUNT:
        raise ValueError(f"Expected {ROI_SLOT_COUNT} float values, got {len(values)}")
    device.write_float(register, [float(v) for v in values])


def _read_u16x16(device: TcpDevice, register: int) -> list[int]:
    reply = device.read_u16(register)
    if reply is None:
        raise RuntimeError(f"No reply reading register {register}")
    payload = reply.payload
    if isinstance(payload, list):
        result = [int(v) & 0xFFFF for v in payload]
        result.extend([0] * (ROI_SLOT_COUNT - len(result)))
        return result[:ROI_SLOT_COUNT]
    return [int(payload) & 0xFFFF] + [0] * (ROI_SLOT_COUNT - 1)


def _write_u16x16(device: TcpDevice, register: int, values: list[int]) -> None:
    if len(values) != ROI_SLOT_COUNT:
        raise ValueError(f"Expected {ROI_SLOT_COUNT} u16 values, got {len(values)}")
    device.write_u16(register, [int(v) & 0xFFFF for v in values])


def _read_position(device: TcpDevice, register: int) -> tuple[float, float]:
    reply = device.read_float(register)
    if reply is None:
        raise RuntimeError(f"No reply reading register {register}")
    payload = reply.payload
    if isinstance(payload, list) and len(payload) >= 2:
        return float(payload[0]), float(payload[1])
    if isinstance(payload, list) and len(payload) == 1:
        return float(payload[0]), 0.0
    if isinstance(payload, (int, float)):
        return float(payload), 0.0
    raise RuntimeError(f"LOCALIZER_POSITION payload unexpected: {payload!r}")


def _event_type_name(value: int) -> str:
    return {
        ROI_EVENT_ENTER: "enter",
        ROI_EVENT_EXIT: "exit",
        ROI_EVENT_DWELL: "dwell",
    }.get(value, f"unknown({value})")


def _approx_equal(a: float, b: float, tol: float = 1e-5) -> bool:
    return abs(a - b) <= tol


def _set_slot(values: list[float], index: int, new_value: float) -> list[float]:
    out = list(values)
    out[index] = float(new_value)
    return out


def _set_slot_u16(values: list[int], index: int, new_value: int) -> list[int]:
    out = list(values)
    out[index] = int(new_value) & 0xFFFF
    return out


def _print_triangle(ax: int, ay: int, bx: int, by: int, cx: int, cy: int) -> None:
    print(
        "    triangle="
        f"A({ax}, {ay}) "
        f"B({bx}, {by}) "
        f"C({cx}, {cy})"
    )


def _plot_limits(
    enable_mask: int,
    ax_values: list[float],
    ay_values: list[float],
    bx_values: list[float],
    by_values: list[float],
    cx_values: list[float],
    cy_values: list[float],
    selected_index: int,
) -> tuple[tuple[float, float], tuple[float, float]]:
    xs: list[float] = []
    ys: list[float] = []

    for i in range(ROI_SLOT_COUNT):
        if (enable_mask & (1 << i)) or i == selected_index:
            xs.extend([ax_values[i], bx_values[i], cx_values[i]])
            ys.extend([ay_values[i], by_values[i], cy_values[i]])

    if not xs or not ys:
        return (-200.0, 200.0), (-200.0, 200.0)

    min_x = min(xs)
    max_x = max(xs)
    min_y = min(ys)
    max_y = max(ys)
    dx = max(max_x - min_x, 50.0)
    dy = max(max_y - min_y, 50.0)
    margin = 0.2 * max(dx, dy)
    return (min_x - margin, max_x + margin), (min_y - margin, max_y + margin)


def _create_visualizer(
    enable_mask: int,
    selected_index: int,
    ax_values: list[float],
    ay_values: list[float],
    bx_values: list[float],
    by_values: list[float],
    cx_values: list[float],
    cy_values: list[float],
    trail_length: int,
) -> Any:
    try:
        import matplotlib.pyplot as plt
        from matplotlib.patches import Polygon
    except ImportError:
        print(" Visualization disabled: matplotlib is not installed")
        return None
    except Exception as exc:
        print(f" Visualization disabled: matplotlib init failed: {exc}")
        return None

    plt.ion()
    fig, ax = plt.subplots(figsize=(8, 7))
    ax.set_title("ROI occupancy monitor")
    ax.set_xlabel("X [mm]")
    ax.set_ylabel("Y [mm]")
    ax.grid(True, alpha=0.25)

    selected_patch = None
    for i in range(ROI_SLOT_COUNT):
        if not ((enable_mask & (1 << i)) or i == selected_index):
            continue

        points = [
            (ax_values[i], ay_values[i]),
            (bx_values[i], by_values[i]),
            (cx_values[i], cy_values[i]),
        ]
        is_selected = i == selected_index
        patch = Polygon(
            points,
            closed=True,
            facecolor="tab:orange" if is_selected else "tab:blue",
            edgecolor="tab:red" if is_selected else "tab:blue",
            alpha=0.32 if is_selected else 0.12,
            linewidth=1.8 if is_selected else 1.2,
        )
        ax.add_patch(patch)
        cx_t = (points[0][0] + points[1][0] + points[2][0]) / 3.0
        cy_t = (points[0][1] + points[1][1] + points[2][1]) / 3.0
        ax.text(cx_t, cy_t, f"ROI {i}", fontsize=8, alpha=0.8)
        if is_selected:
            selected_patch = patch

    ax.set_xlim(-50, 350)
    ax.set_ylim(-50, 350)

    trail_line, = ax.plot([], [], "-", lw=1.4, color="tab:green", alpha=0.8, label="trajectory")
    point = ax.scatter([], [], s=55, c="tab:red", label="current position", zorder=5)
    status_text = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top", ha="left")
    ax.legend(loc="upper right")

    return {
        "plt": plt,
        "fig": fig,
        "trail_line": trail_line,
        "point": point,
        "status_text": status_text,
        "selected_patch": selected_patch,
        "path_x": [],
        "path_y": [],
        "trail_length": max(1, int(trail_length)),
    }


def _update_visualizer(
    viz: Any, x_mm: float, y_mm: float, selected_in: bool, last_event: str, per_roi_status: list[str] | None = None
) -> None:
    if viz is None:
        return

    path_x: list[float] = viz["path_x"]
    path_y: list[float] = viz["path_y"]
    path_x.append(x_mm)
    path_y.append(y_mm)
    limit = viz["trail_length"]
    if len(path_x) > limit:
        del path_x[:-limit]
        del path_y[:-limit]

    viz["trail_line"].set_data(path_x, path_y)
    viz["point"].set_offsets([[x_mm, y_mm]])

    selected_patch = viz["selected_patch"]
    if selected_patch is not None:
        selected_patch.set_alpha(0.42 if selected_in else 0.18)

    status_lines = [f"pos=({x_mm:7.2f}, {y_mm:7.2f}) mm", f"last_event={last_event}"]
    if per_roi_status:
        status_lines.extend(per_roi_status)
    viz["status_text"].set_text("\n".join(status_lines))

    viz["fig"].canvas.draw_idle()
    viz["plt"].pause(0.001)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Configure and monitor triangle ROI registers on BehaviourBox"
    )
    parser.add_argument("--port", default=_default_port(), help="Serial port")
    parser.add_argument("--timeout", type=float, default=1.0, help="Device timeout in seconds")
    parser.add_argument(
        "--roi-index", nargs='+', type=int, default=[0],
        help="Triangle slot(s) to configure (0-15). Pass one int per ROI.",
    )
    parser.add_argument("--ax", nargs='+', type=int, default=[300], help="A-X coordinate(s), one per ROI")
    parser.add_argument("--ay", nargs='+', type=int, default=[0],      help="A-Y coordinate(s), one per ROI")
    parser.add_argument("--bx", nargs='+', type=int, default=[300], help="B-X coordinate(s), one per ROI")
    parser.add_argument("--by", nargs='+', type=int, default=[300], help="B-Y coordinate(s), one per ROI")
    parser.add_argument("--cx", nargs='+', type=int, default=[200], help="C-X coordinate(s), one per ROI")
    parser.add_argument("--cy", nargs='+', type=int, default=[300], help="C-Y coordinate(s), one per ROI")
    parser.add_argument(
        "--dwell-ms",
        type=int,
        default=1000,
        help="Dwell threshold in milliseconds for the configured ROI",
    )
    parser.add_argument(
        "--enable-localizer-roi",
        dest="enable_localizer_roi",
        action="store_true",
        default=True,
        help="Set LOCALIZER_CONFIG enable + ROI bits before monitoring (default: enabled)",
    )
    parser.add_argument(
        "--disable-localizer-roi",
        dest="enable_localizer_roi",
        action="store_false",
        help="Do not update LOCALIZER_CONFIG; ROI events may not be emitted",
    )
    parser.add_argument(
        "--monitor-seconds",
        type=float,
        default=10.0,
        help="How long to monitor ROI_STATE and ROI_EVENT traffic",
    )
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=0.05,
        help="Polling interval during monitoring",
    )
    parser.add_argument(
        "--disable-at-end",
        action="store_true",
        help="Clear the configured ROI enable bit before exit",
    )
    parser.add_argument(
        "--plot",
        dest="plot",
        action="store_true",
        default=True,
        help="Show live plot with ROIs and current position (default: enabled)",
    )
    parser.add_argument(
        "--no-plot",
        dest="plot",
        action="store_false",
        help="Disable live visualization",
    )
    parser.add_argument(
        "--trail-length",
        type=int,
        default=300,
        help="Number of recent position samples to keep in the plotted trajectory",
    )
    args = parser.parse_args()

    # Expand per-ROI arg lists to match roi-index count.
    roi_count = len(args.roi_index)
    if not all(0 <= idx < ROI_SLOT_COUNT for idx in args.roi_index):
        raise SystemExit("--roi-index must be in [0, 15]")

    def _expand(name: str, raw: list[int]) -> list[int]:
        """Expand a single value or mismatched list to roi_count values."""
        if len(raw) == 1:
            return raw * roi_count
        if len(raw) != roi_count:
            raise SystemExit(
                f"--{name} has {len(raw)} values but --roi-index has {roi_count}; "
                f"pass one value per ROI or a single default."
            )
        return raw

    ax_vals = _expand("ax", args.ax)
    ay_vals = _expand("ay", args.ay)
    bx_vals = _expand("bx", args.bx)
    by_vals = _expand("by", args.by)
    cx_vals = _expand("cx", args.cx)
    cy_vals = _expand("cy", args.cy)

    roi_enable_reg = DEFAULT_ROI_BASE + ROI_ENABLE_REL
    roi_ax_reg = DEFAULT_ROI_BASE + ROI_AX_REL
    roi_ay_reg = DEFAULT_ROI_BASE + ROI_AY_REL
    roi_bx_reg = DEFAULT_ROI_BASE + ROI_BX_REL
    roi_by_reg = DEFAULT_ROI_BASE + ROI_BY_REL
    roi_cx_reg = DEFAULT_ROI_BASE + ROI_CX_REL
    roi_cy_reg = DEFAULT_ROI_BASE + ROI_CY_REL
    roi_dwell_reg = DEFAULT_ROI_BASE + ROI_DWELL_MS_REL
    roi_state_reg = DEFAULT_ROI_BASE + ROI_STATE_REL
    roi_event_reg = DEFAULT_ROI_BASE + ROI_EVENT_REL

    localizer_position_reg = DEFAULT_LOCALIZER_POSITION_REG
    localizer_config_reg = DEFAULT_LOCALIZER_CONFIG_REG

    print(f"Connecting to Harp TcpDevice")
    TcpDev = TcpDevice(window = 5, timeout=args.timeout)
    print(
        f"Using localizer config register {localizer_config_reg} "
        f"localizer position register {localizer_position_reg} "
        f"and ROI base register {DEFAULT_ROI_BASE}"
    )
    

    with TcpDev[0] as device:
        # Set STANDBY to stop any event streaming (e.g. position events) that
        # would otherwise flood the serial buffer and desync the frame parser.
        # device.set_mode(OperationMode.ACTIVE)
        time.sleep(0.15)          # let the parse thread drain buffered bytes
        device.get_events()       # discard events that arrived before standby
        try:
            device.info()
        except Exception as exc:
            print(f"device.info() failed, continuing: {exc}")

        print("\n[1] Reading current ROI configuration")
        enable_mask_before = _read_u16(device, roi_enable_reg)
        ax_values = _read_u16x16(device, roi_ax_reg)
        ay_values = _read_u16x16(device, roi_ay_reg)
        bx_values = _read_u16x16(device, roi_bx_reg)
        by_values = _read_u16x16(device, roi_by_reg)
        cx_values = _read_u16x16(device, roi_cx_reg)
        cy_values = _read_u16x16(device, roi_cy_reg)
        dwell_values = _read_u16x16(device, roi_dwell_reg)
        state_before = _read_u16(device, roi_state_reg)

        print(f"    enable_mask=0x{enable_mask_before:04X}")
        print(f"    state=0x{state_before:04X}")
        for i, idx in enumerate(args.roi_index):
            _print_triangle(
                ax_values[idx], ay_values[idx], bx_values[idx],
                by_values[idx], cx_values[idx], cy_values[idx],
            )
            print(f"    dwell_ms[{idx}]={dwell_values[idx]}")

        print("\n[3] Writing ROI arrays for selected slots")
        # Build expanded write buffers, one per configured slot.
        ax_w = [ax_new for ax_new in (ax_values.copy() for _ in args.roi_index)]
        ay_w = [ay_new for ay_new in (ay_values.copy() for _ in args.roi_index)]
        bx_w = [bx_w_ for bx_w_ in (bx_values.copy() for _ in args.roi_index)]
        by_w = [by_w_ for by_w_ in (by_values.copy() for _ in args.roi_index)]
        cx_w = [cx_w_ for cx_w_ in (cx_values.copy() for _ in args.roi_index)]
        cy_w = [cy_w_ for cy_w_ in (cy_values.copy() for _ in args.roi_index)]
        dwell_w = [dw for dw in (dwell_values.copy() for _ in args.roi_index)]

        # Write each configured slot.
        for i, idx in enumerate(args.roi_index):
            ax_w[i] = _set_slot_u16(ax_w[i],  idx, ax_vals[i])
            ay_w[i] = _set_slot_u16(ay_w[i],  idx, ay_vals[i])
            bx_w[i] = _set_slot_u16(bx_w[i],  idx, bx_vals[i])
            by_w[i] = _set_slot_u16(by_w[i],  idx, by_vals[i])
            cx_w[i] = _set_slot_u16(cx_w[i],  idx, cx_vals[i])
            cy_w[i] = _set_slot_u16(cy_w[i],  idx, cy_vals[i])
            dwell_w[i] = _set_slot_u16(dwell_w[i], idx, args.dwell_ms)

        # Merge into full arrays and write.
        ax_new = list(ax_values)
        ay_new = list(ay_values)
        bx_new = list(bx_values)
        by_new = list(by_values)
        cx_new = list(cx_values)
        cy_new = list(cy_values)
        dwell_new = list(dwell_values)
        for i, idx in enumerate(args.roi_index):
            ax_new[idx]  = ax_w[i][idx]
            ay_new[idx]  = ay_w[i][idx]
            bx_new[idx]  = bx_w[i][idx]
            by_new[idx]  = by_w[i][idx]
            cx_new[idx]  = cx_w[i][idx]
            cy_new[idx]  = cy_w[i][idx]
            dwell_new[idx] = dwell_w[i][idx]

        _write_u16x16(device, roi_ax_reg, ax_new)
        # breakpoint()
        _write_u16x16(device, roi_ay_reg, ay_new)
        _write_u16x16(device, roi_bx_reg, bx_new)
        _write_u16x16(device, roi_by_reg, by_new)
        _write_u16x16(device, roi_cx_reg, cx_new)
        _write_u16x16(device, roi_cy_reg, cy_new)
        _write_u16x16(device, roi_dwell_reg, dwell_new)

        print("    wrote configured ROI slots:")
        for i, idx in enumerate(args.roi_index):
            print(f"      [{idx}] A({ax_vals[i]}, {ay_vals[i]}) "
                  f"B({bx_vals[i]}, {by_vals[i]}) "
                  f"C({cx_vals[i]}, {cy_vals[i]})  dwell={args.dwell_ms} ms")

        print("\n[4] Reading back ROI arrays")
        ax_rb = _read_u16x16(device, roi_ax_reg)
        ay_rb = _read_u16x16(device, roi_ay_reg)
        bx_rb = _read_u16x16(device, roi_bx_reg)
        by_rb = _read_u16x16(device, roi_by_reg)
        cx_rb = _read_u16x16(device, roi_cx_reg)
        cy_rb = _read_u16x16(device, roi_cy_reg)
        dwell_rb = _read_u16x16(device, roi_dwell_reg)

        for i, idx in enumerate(args.roi_index):
            print(f"\n    ROI slot [{idx}]:")
            checks = [
                ("AX", ax_rb[idx] == ax_vals[i]),
                ("AY", ay_rb[idx] == ay_vals[i]),
                ("BX", bx_rb[idx] == bx_vals[i]),
                ("BY", by_rb[idx] == by_vals[i]),
                ("CX", cx_rb[idx] == cx_vals[i]),
                ("CY", cy_rb[idx] == cy_vals[i]),
                ("DWELL_MS", dwell_rb[idx] == args.dwell_ms),
            ]
            for name, ok in checks:
                print(f"      {name:8s}: {'OK' if ok else 'MISMATCH'}")

        print("\n[5] Enabling selected ROI slots")
        enable_mask_after = enable_mask_before
        for idx in args.roi_index:
            enable_mask_after |= 1 << idx
        _write_u16(device, roi_enable_reg, enable_mask_after)
        enable_mask_rb = _read_u16(device, roi_enable_reg)
        print(
            f"    enable_mask: 0x{enable_mask_before:04X} -> 0x{enable_mask_rb:04X}"
        )

        if args.enable_localizer_roi:
            print("\n[2] Enabling localizer + ROI event generation")
            localizer_cfg = _read_u8(device, localizer_config_reg)
            new_localizer_cfg = (
                localizer_cfg
                | LOCALIZER_CONFIG_ENABLE_MASK
                | LOCALIZER_CONFIG_STREAM_POSITION_MASK
                | LOCALIZER_CONFIG_ENABLE_ROI_MASK
            )
            print(
                f"    localizer_config: 0x{localizer_cfg:02X} -> 0x{new_localizer_cfg:02X}"
            )
            _write_u8(device, localizer_config_reg, new_localizer_cfg)
            localizer_cfg_rb = _read_u8(device, localizer_config_reg)
            print(f"    readback localizer_config=0x{localizer_cfg_rb:02X}")


        print("\n[6] Optional direct read of ROI_EVENT register")
        try:
            event_reply = device.read_u8(roi_event_reg)
            if event_reply is not None:
                payload = event_reply.payload
                if isinstance(payload, list) and len(payload) >= 2:
                    idx, evt = int(payload[0]), int(payload[1])
                    print(
                        f"    ROI_EVENT register snapshot: roi={idx}, type={_event_type_name(evt)}"
                    )
                else:
                    print(f"    ROI_EVENT register snapshot: {payload!r}")
        except Exception as exc:
            print(f"    ROI_EVENT direct read failed, continuing: {exc}")

        # Switch to ACTIVE so the device emits ROI events during monitoring.
        device.set_mode(OperationMode.ACTIVE)
        device.get_events()       # discard any events accumulated during config

        print(
            f"\n[7] Monitoring ROI_STATE and ROI_EVENT for {args.monitor_seconds:.2f} s"
        )
        print("    Move the animal/object in and out of the configured triangle to observe events.")
        deadline = time.time() + args.monitor_seconds

        # Per-ROI tracking.
        last_state = _read_u16(device, roi_state_reg)
        per_roi_event_count: dict[int, int] = {idx: 0 for idx in args.roi_index}
        last_event = "none"

        viz = None
        if args.plot:
            viz = _create_visualizer(
                enable_mask_rb,
                -1,                       # no longer a single "selected" ROI
                ax_rb, ay_rb, bx_rb, by_rb, cx_rb, cy_rb,
                args.trail_length,
            )
            if viz is not None:
                print("    Visualization active: ROIs + position + trajectory")

        while time.time() < deadline:
            x_mm = None
            y_mm = None

            try:
                state_now = _read_u16(device, roi_state_reg)
                for idx in args.roi_index:
                    bit = 1 << idx
                    old_in = (last_state & bit) != 0
                    new_in = (state_now & bit) != 0
                    if old_in != new_in:
                        print(
                            f"    STATE change: 0x{last_state:04X} -> 0x{state_now:04X} "
                            f"(roi[{idx}] {'IN' if old_in else 'OUT'} -> "
                            f"{'IN' if new_in else 'OUT'})"
                        )
                last_state = state_now
            except Exception as exc:
                print(f"    ROI_STATE read failed: {exc}")

            try:
                events = device.get_events()
            except Exception as exc:
                print(f"    get_events() failed: {exc}")
                events = []

            for event in events:
                # Position event — update live plot coordinates.
                if event.address == localizer_position_reg:
                    payload = event.payload
                    try:
                        if isinstance(payload, list) and len(payload) >= 2:
                            x_mm, y_mm = float(payload[0]), float(payload[1])
                        elif isinstance(payload, (int, float)):
                            x_mm, y_mm = float(payload), 0.0
                    except Exception:
                        pass
                    continue

                if event.address != roi_event_reg:
                    continue
                payload = event.payload
                if not (isinstance(payload, list) and len(payload) >= 2):
                    continue
                roi_idx, evt_type = int(payload[0]), int(payload[1])
                if roi_idx in per_roi_event_count:
                    per_roi_event_count[roi_idx] += 1
                last_event = f"roi={roi_idx} {_event_type_name(evt_type)}"
                print(
                    f"    ROI_EVENT: roi={roi_idx} type={_event_type_name(evt_type)}"
                )

            if x_mm is not None and y_mm is not None and viz is not None:
                # Determine which configured ROIs the position is inside.
                selected_bits = [
                    (last_state & (1 << idx)) != 0 for idx in args.roi_index
                ]
                summary_parts = []
                for i, idx in enumerate(args.roi_index):
                    status = "IN" if selected_bits[i] else "OUT"
                    summary_parts.append(f"[{idx}]={status}")
                _update_visualizer(
                    viz, x_mm, y_mm, any(selected_bits), last_event, per_roi_status=summary_parts
                )

            time.sleep(args.poll_interval)

        # Print per-ROI event counts.
        print("\n    Per-ROI event summary:")
        total_events = sum(per_roi_event_count.values())
        for idx in args.roi_index:
            print(f"      roi[{idx}]: {per_roi_event_count[idx]} events")
        print(
            f"    final_state=0x{last_state:04X}"
        )

        if args.disable_at_end:
            print("\n[8] Disabling configured ROI slots")
            cleared_mask = enable_mask_rb
            for idx in args.roi_index:
                cleared_mask &= ~(1 << idx)
            _write_u16(device, roi_enable_reg, cleared_mask)
            cleared_mask_rb = _read_u16(device, roi_enable_reg)
            print(f"    enable_mask readback=0x{cleared_mask_rb:04X}")

        if viz is not None:
            viz["plt"].ioff()
            viz["plt"].show()

    print("\nROI test complete.")


if __name__ == "__main__":
    main()