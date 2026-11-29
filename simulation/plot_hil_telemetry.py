import argparse
from pathlib import Path
import re
import numpy as np
import matplotlib.pyplot as plt


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture or parse ESP32 HIL_CSV serial telemetry and plot real hardware-in-the-loop step responses."
    )
    parser.add_argument(
        "--log-file", type=str, default=None,
        help="Path to a captured serial log file containing HIL_CSV,... lines"
    )
    parser.add_argument(
        "--port", type=str, default=None,
        help="Optional COM port (e.g., COM5) to record live telemetry directly from the ESP32"
    )
    parser.add_argument(
        "--baud", type=int, default=115200,
        help="Serial baud rate when recording from --port (default: 115200)"
    )
    parser.add_argument(
        "--duration", type=float, default=8.0,
        help="Recording duration in seconds when capturing from --port (default: 8.0)"
    )
    parser.add_argument(
        "--save-out", type=str, default=None,
        help="Optional path to save captured raw log lines when recording from --port"
    )
    parser.add_argument(
        "--save-plot", type=str, default=None,
        help="Optional path to save the rendered matplotlib figure (e.g., docs/hil_step_response.png)"
    )
    return parser.parse_args()


def parse_hil_lines(lines: list[str]) -> np.ndarray:
    rows = []
    ansi_escape = re.compile(r"\x1B(?:[@-Z\\-_]|\[[0-?]*[ -/]*[@-~])")
    for raw in lines:
        clean = ansi_escape.sub("", raw).strip()
        idx = clean.find("HIL_CSV,")
        if idx == -1:
            continue
        parts = clean[idx:].split(",")
        if len(parts) != 10:
            continue
        try:
            vals = [float(x) for x in parts[1:]]
            rows.append(vals)
        except ValueError:
            continue
    return np.array(rows, dtype=np.float64)


def record_from_serial(port: str, baud: int, duration: float, save_out: str | None) -> list[str]:
    import time
    import serial

    print(f"Connecting to {port} @ {baud} baud for {duration:.1f}s...")
    captured = []
    with serial.Serial(port, baud, timeout=0.25) as ser:
        t0 = time.monotonic()
        while (time.monotonic() - t0) < duration:
            line = ser.readline().decode("utf-8", errors="ignore")
            if line:
                captured.append(line)
    if save_out:
        out_path = Path(save_out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text("".join(captured), encoding="utf-8")
        print(f"Saved raw telemetry log to: {out_path.resolve()}")
    return captured


def main() -> None:
    args = parse_args()

    if args.port:
        lines = record_from_serial(args.port, args.baud, args.duration, args.save_out)
    elif args.log_file:
        lines = Path(args.log_file).read_text(encoding="utf-8", errors="ignore").splitlines()
    else:
        raise SystemExit("Provide either --log-file <path> or --port COM5 to plot ESP32 HIL telemetry.")

    data = parse_hil_lines(lines)
    if data.size == 0:
        raise SystemExit("No valid 'HIL_CSV,...' lines found in the provided input.")

    t = data[:, 0] - data[0, 0]
    yaw, yaw_ref, yaw_rate, u_yaw = data[:, 1], data[:, 2], data[:, 3], data[:, 4]
    pitch, pitch_ref, pitch_rate, u_pitch = data[:, 5], data[:, 6], data[:, 7], data[:, 8]

    fig, ax = plt.subplots(5, 1, figsize=(10, 11), sharex=True)
    fig.suptitle("ESP32 Real-Time Hardware-in-the-Loop (HIL) DLQR Step Response", fontsize=13, fontweight="bold")

    ax[0].plot(t, yaw, label="ESP32 Yaw x[0] (rad)", linewidth=1.8)
    ax[0].step(t, yaw_ref, color="r", linestyle="--", where="post", label="Yaw Target Ref (rad)")
    ax[0].set_ylabel("Yaw (rad)")
    ax[0].legend(loc="upper right")
    ax[0].grid(True, alpha=0.4)

    ax[1].plot(t, yaw_rate, color="tab:orange", label="ESP32 Yaw Rate x[1] (rad/s)", linewidth=1.6)
    ax[1].axhline(0.0, color="r", linestyle="--", alpha=0.6)
    ax[1].set_ylabel("Yaw Rate (rad/s)")
    ax[1].legend(loc="upper right")
    ax[1].grid(True, alpha=0.4)

    ax[2].plot(t, pitch, color="tab:green", label="ESP32 Pitch x[2] (rad)", linewidth=1.8)
    ax[2].step(t, pitch_ref, color="r", linestyle="--", where="post", label="Pitch Target Ref (rad)")
    ax[2].set_ylabel("Pitch (rad)")
    ax[2].legend(loc="upper right")
    ax[2].grid(True, alpha=0.4)

    ax[3].plot(t, pitch_rate, color="tab:purple", label="ESP32 Pitch Rate x[3] (rad/s)", linewidth=1.6)
    ax[3].axhline(0.0, color="r", linestyle="--", alpha=0.6)
    ax[3].set_ylabel("Pitch Rate (rad/s)")
    ax[3].legend(loc="upper right")
    ax[3].grid(True, alpha=0.4)

    ax[4].plot(t, u_yaw, label="Yaw Control Torque u_y (N*m)", linewidth=1.6)
    ax[4].plot(t, u_pitch, label="Pitch Control Torque u_p (N*m)", linewidth=1.6)
    ax[4].set_ylabel("Torque (N*m)")
    ax[4].set_xlabel("Time (s)")
    ax[4].legend(loc="upper right")
    ax[4].grid(True, alpha=0.4)

    plt.tight_layout()
    if args.save_plot:
        out_plot = Path(args.save_plot)
        out_plot.parent.mkdir(parents=True, exist_ok=True)
        plt.savefig(out_plot, dpi=200, bbox_inches="tight")
        print(f"Saved HIL plot to: {out_plot.resolve()}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
