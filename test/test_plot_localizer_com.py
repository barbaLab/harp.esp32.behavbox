from __future__ import annotations

import argparse
import os
import struct
import time
from typing import Any

from harp.serial.device import Device


# Current register layout on the ROI branch:
# APP_REG_START_ADDRESS = 32
# StatusLED block: 4 regs (32..35)
# Door block: 4 regs (36..39)
# Localizer block: 5 regs (40..44)
REG_LOCALIZER_CONFIG = 43
REG_LOCALIZER_POSITION = 44
REG_LOCALIZER_WEIGHT = 45
REG_LOCALIZER_MIN_WEIGHT = 46
REG_LOCALIZER_FILTER_ALPHA = 47

LOCALIZER_CONFIG_ENABLE_MASK = 0x01
LOCALIZER_CONFIG_STREAM_POSITION_MASK = 1 << 1
LOCALIZER_CONFIG_STREAM_WEIGHT_MASK = 1 << 2
LOCALIZER_CONFIG_ENABLE_ROI_MASK = 1 << 3

POSITION_FMT = "<2f"
WEIGHT_FMT = "<f"


def _default_port() -> str:
    if os.name == "posix":
        return "/dev/ttyACM0"
    return "COM5"

def _to_payload_bytes(reply: Any) -> bytes:
    payload = getattr(reply, "payload", reply)

    if payload is None:
        return b""
    if isinstance(payload, (bytes, bytearray)):
        return bytes(payload)
    if isinstance(payload, int):
        return bytes([payload & 0xFF])
    if isinstance(payload, (list, tuple)):
        if all(isinstance(x, float) for x in payload):
            return b"".join(struct.pack("<f", float(x)) for x in payload)
        return bytes(int(v) & 0xFF for v in payload)
    if isinstance(payload, float):
        return struct.pack("<f", payload)

    try:
        return bytes(payload)
    except TypeError as exc:
        raise TypeError(f"Unsupported payload type: {type(payload)!r}") from exc

def _event_address(event: Any) -> int | None:
    addr = getattr(event, "address", None)
    if addr is not None:
        return int(addr)

    header = getattr(event, "header", None)
    if header is not None:
        addr = getattr(header, "address", None)
        if addr is not None:
            return int(addr)
    return None


def _read_payload(device: Device, register: int) -> bytes:
    return _to_payload_bytes(device.read_u8(register))


def _read_u8(device: Device, register: int) -> int:
    payload = _read_payload(device, register)
    if not payload:
        raise RuntimeError(f"Register {register} payload is empty")
    return int(payload[0])


def _write_u8(device: Device, register: int, value: int) -> None:
    device.write_u8(register, int(value) & 0xFF)


def _decode_position(raw: Any) -> tuple[float, float]:
    payload = getattr(raw, "payload", raw)

    if isinstance(payload, (list, tuple)) and len(payload) == 2 and all(
        isinstance(v, (float, int)) for v in payload
    ):
        return float(payload[0]), float(payload[1])

    if isinstance(payload, float):
        return float(payload), 0.0

    data = _to_payload_bytes(raw)
    expected_xy = struct.calcsize(POSITION_FMT)
    if len(data) >= expected_xy:
        return struct.unpack(POSITION_FMT, data[:expected_xy])

    expected_x = struct.calcsize("<f")
    if len(data) >= expected_x:
        return float(struct.unpack("<f", data[:expected_x])[0]), 0.0

    raise RuntimeError(
        f"LOCALIZER_POSITION payload too short: expected at least {expected_x} bytes, got {len(data)}"
    )


def _read_position(device: Device) -> tuple[float, float]:
    return _decode_position(device.read_u8(REG_LOCALIZER_POSITION))


def _read_weight(device: Device) -> float:
    payload = _read_payload(device, REG_LOCALIZER_WEIGHT)
    expected = struct.calcsize(WEIGHT_FMT)
    if len(payload) < expected:
        raise RuntimeError(
            f"LOCALIZER_WEIGHT payload too short: expected {expected} bytes, got {len(payload)}"
        )
    return float(struct.unpack(WEIGHT_FMT, payload[:expected])[0])


def run_plot_mode(device: Device, duration_s: float, poll_s: float = 0.02) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise RuntimeError(
            "matplotlib is required for plotting. Install with: pip install matplotlib"
        ) from exc

    plt.ion()
    fig, ax = plt.subplots(figsize=(7, 6))
    ax.set_title("Localizer center of mass")
    ax.set_xlabel("X [mm]")
    ax.set_ylabel("Y [mm]")
    ax.grid(True, alpha=0.3)
    ax.set_xlim(-50, 350)
    ax.set_ylim(-50, 350)

    path_x: list[float] = []
    path_y: list[float] = []
    line, = ax.plot([], [], "-", lw=1.5, alpha=0.85, label="path")
    point = ax.scatter([], [], s=45, c="tab:red", label="current")
    ax.legend(loc="upper right")

    start = time.time()
    deadline = start + duration_s
    event_count = 0
    poll_count = 0

    print(f"[PLOT] Running localizer plot for {duration_s:.1f} s")
    while time.time() < deadline:
        updated = False

        try:
            events = device.get_events()
        except Exception as exc:
            print(f"get_events() failed, continuing: {exc}")
            events = []

        for event in events:
            addr = _event_address(event)
            if addr == REG_LOCALIZER_POSITION:
                try:
                    x_mm, y_mm = _decode_position(event)
                except Exception as exc:
                    print(f"LOCALIZER_POSITION event decode failed, continuing: {exc}")
                    continue
                path_x.append(x_mm)
                path_y.append(y_mm)
                line.set_data(path_x, path_y)
                point.set_offsets([[x_mm, y_mm]])
                event_count += 1
                updated = True
                if event_count % 20 == 0:
                    print(f"    EVENT t={time.time() - start:5.1f}s pos=({x_mm:7.2f}, {y_mm:7.2f}) mm")

        if not updated:
            try:
                x_mm, y_mm = _read_position(device)
                path_x.append(x_mm)
                path_y.append(y_mm)
                line.set_data(path_x, path_y)
                point.set_offsets([[x_mm, y_mm]])
                poll_count += 1
                updated = True
                if poll_count % 20 == 0:
                    print(f"    POLL  t={time.time() - start:5.1f}s pos=({x_mm:7.2f}, {y_mm:7.2f}) mm")
            except Exception as exc:
                print(f"LOCALIZER_POSITION read failed, continuing: {exc}")

        if updated:
            fig.canvas.draw_idle()
            plt.pause(0.001)

        time.sleep(poll_s)

    print(f"[PLOT] Done. position events={event_count}, poll samples={poll_count}")
    plt.ioff()
    plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Plot current center-of-mass position from the localizer app"
    )
    parser.add_argument("--port", default=_default_port(), help="Serial port (default: COM5 or /dev/ttyACM0)")
    parser.add_argument("--timeout", type=float, default=1.0, help="Device timeout in seconds")
    parser.add_argument("--duration", type=float, default=30.0, help="Plot duration in seconds")
    parser.add_argument("--poll-interval", type=float, default=0.02, help="Polling interval in seconds")
    parser.add_argument("--stream", action="store_true", help="Enable LOCALIZER_POSITION event streaming")
    parser.add_argument("--stream-weight", action="store_true", help="Enable LOCALIZER_WEIGHT event streaming too")
    parser.add_argument("--enable-roi", action="store_true", help="Also set the ROI-enable bit in LOCALIZER_CONFIG")
    parser.add_argument("--min-weight", type=float, default=None, help="Optionally set LOCALIZER_MIN_WEIGHT before plotting")
    parser.add_argument("--filter-alpha", type=float, default=None, help="Optionally set LOCALIZER_FILTER_ALPHA before plotting")
    args = parser.parse_args()

    print(f"Connecting to {args.port!r}")

    with Device(args.port, timeout=args.timeout) as device:
        try:
            print(device.info())
        except Exception as exc:
            print(f"device.info() failed, continuing: {exc}")

        print("\n[1] Reading localizer state")
        localizer_cfg = _read_u8(device, REG_LOCALIZER_CONFIG)
        print(f"    LOCALIZER_CONFIG=0x{localizer_cfg:02X}")

        if args.stream or args.stream_weight or args.enable_roi:
            print("[2] Updating LOCALIZER_CONFIG")
            new_cfg = localizer_cfg | LOCALIZER_CONFIG_ENABLE_MASK
            if args.stream:
                new_cfg |= LOCALIZER_CONFIG_STREAM_POSITION_MASK
            if args.stream_weight:
                new_cfg |= LOCALIZER_CONFIG_STREAM_WEIGHT_MASK
            if args.enable_roi:
                new_cfg |= LOCALIZER_CONFIG_ENABLE_ROI_MASK
            print(f"    write LOCALIZER_CONFIG: 0x{localizer_cfg:02X} -> 0x{new_cfg:02X}")
            _write_u8(device, REG_LOCALIZER_CONFIG, new_cfg)
            localizer_cfg = _read_u8(device, REG_LOCALIZER_CONFIG)
            print(f"    readback LOCALIZER_CONFIG=0x{localizer_cfg:02X}")

        if args.min_weight is not None:
            print("[3] Writing LOCALIZER_MIN_WEIGHT")
            payload = struct.pack("<f", float(args.min_weight))
            device.write_u8(REG_LOCALIZER_MIN_WEIGHT, list(payload))
            print(f"    min_weight set to {args.min_weight:.3f}")

        if args.filter_alpha is not None:
            print("[4] Writing LOCALIZER_FILTER_ALPHA")
            alpha = max(0.0, min(1.0, float(args.filter_alpha)))
            payload = struct.pack("<f", alpha)
            device.write_u8(REG_LOCALIZER_FILTER_ALPHA, list(payload))
            print(f"    filter_alpha set to {alpha:.3f}")

        print("[5] Reading current position and weight")
        try:
            x_mm, y_mm = _read_position(device)
            print(f"    LOCALIZER_POSITION=({x_mm:.3f}, {y_mm:.3f}) mm")
        except Exception as exc:
            print(f"    LOCALIZER_POSITION read failed: {exc}")

        try:
            weight = _read_weight(device)
            print(f"    LOCALIZER_WEIGHT={weight:.3f}")
        except Exception as exc:
            print(f"    LOCALIZER_WEIGHT read failed: {exc}")

        run_plot_mode(device, duration_s=args.duration, poll_s=args.poll_interval)

    print("\nLocalizer plot complete.")


if __name__ == "__main__":
    main()
