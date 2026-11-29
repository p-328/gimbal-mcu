import argparse
import numpy as np
import matplotlib.pyplot as plt
from scipy import signal, linalg
from typing import Tuple


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="2-Axis Gimbal Discrete-Time State-Space (ZOH + DLQR) Simulator"
    )
    parser.add_argument(
        "--dt", type=float, default=0.005,
        help="MCU control loop sample time in seconds (default: 0.005)"
    )
    parser.add_argument(
        "--steps", type=int, default=1000,
        help="Number of simulation steps (default: 1000)"
    )
    parser.add_argument(
        "--x0", type=float, nargs=4,
        default=[np.pi / 3, -np.pi / 8, np.pi / 2, np.pi / 10],
        metavar=("YAW", "YAW_RATE", "PITCH", "PITCH_RATE"),
        help="Initial state [yaw (rad), yaw_rate (rad/s), pitch (rad), pitch_rate (rad/s)]"
    )
    parser.add_argument(
        "--xref", type=float, nargs=4,
        default=[np.pi / 6, 0.0, -np.pi / 12, 0.0],
        metavar=("YAW_REF", "YAW_RATE_REF", "PITCH_REF", "PITCH_RATE_REF"),
        help="Target reference state [yaw (rad), yaw_rate (rad/s), pitch (rad), pitch_rate (rad/s)]"
    )
    parser.add_argument(
        "--inertia", type=float, nargs=2, default=[0.000052, 0.000018],
        metavar=("J_YAW", "J_PITCH"),
        help="Moments of inertia [J_y, J_p] in kg*m^2 for Freenove Breakout + SM-S2309S (default: 0.000052 0.000018)"
    )
    parser.add_argument(
        "--damping", type=float, nargs=2, default=[0.0012, 0.0006],
        metavar=("B_YAW", "B_PITCH"),
        help="Viscous damping [b_y, b_p] in N*m*s/rad for SM-S2309S geartrain (default: 0.0012 0.0006)"
    )
    parser.add_argument(
        "--q-diag", type=float, nargs=4, default=[25.0, 0.02, 25.0, 0.02],
        metavar=("Q_YAW", "Q_WY", "Q_PITCH", "Q_WP"),
        help="LQR state cost diagonal entries (default: 25.0 0.02 25.0 0.02)"
    )
    parser.add_argument(
        "--r-diag", type=float, nargs=2, default=[5000.0, 5000.0],
        metavar=("R_YAW", "R_PITCH"),
        help="LQR control effort cost diagonal entries (default: 5000.0 5000.0)"
    )
    parser.add_argument(
        "--save-plot", type=str, default=None,
        help="Optional path to save the figure (e.g., docs/dlqr_convergence.png) instead of only showing it"
    )
    return parser.parse_args()


def step_zoh(x: np.ndarray, u: np.ndarray, A_d: np.ndarray, B_d: np.ndarray) -> np.ndarray:
    """Exact discrete-time state update under Zero-Order Hold."""
    return A_d @ x + B_d @ u


def loop(
    x: np.ndarray,
    x_ref: np.ndarray,
    K: np.ndarray,
    A_d: np.ndarray,
    B_d: np.ndarray,
    num_t: int
) -> Tuple[np.ndarray, np.ndarray]:
    x_hist = np.zeros((num_t, x.shape[0]), dtype=np.float64)
    u_hist = np.zeros((num_t, B_d.shape[1]), dtype=np.float64)

    for k in range(num_t):
        x_hist[k] = x
        u = -K @ (x - x_ref)
        u_hist[k] = u
        x = step_zoh(x, u, A_d, B_d)

    return x_hist, u_hist


def main() -> None:
    args = parse_args()

    t_step = args.dt
    num_t = args.steps
    x = np.array(args.x0, dtype=np.float64)
    x_ref = np.array(args.xref, dtype=np.float64)
    J_y, J_p = args.inertia
    b_y, b_p = args.damping

    # Continuous-Time Gimbal Physical Model (dx/dt = A*x + B*u)
    A = np.array([
        [0.0, 1.0,       0.0, 0.0      ],
        [0.0, -b_y/J_y,  0.0, 0.0      ],
        [0.0, 0.0,       0.0, 1.0      ],
        [0.0, 0.0,       0.0, -b_p/J_p ]
    ], dtype=np.float64)

    B = np.array([
        [0.0,   0.0  ],
        [1/J_y, 0.0  ],
        [0.0,   0.0  ],
        [0.0,   1/J_p]
    ], dtype=np.float64)

    C = np.identity(4, dtype=np.float64)
    D = np.zeros((4, 2), dtype=np.float64)

    # Exact Zero-Order Hold (ZOH) Discretization: x[k+1] = A_d * x[k] + B_d * u[k]
    A_d, B_d, C_d, D_d, _ = signal.cont2discrete((A, B, C, D), t_step, method="zoh")

    # Discrete-Time LQR Controller Design
    Q = np.diag(args.q_diag)
    R = np.diag(args.r_diag)
    P = linalg.solve_discrete_are(A_d, B_d, Q, R)
    K = np.linalg.inv(R + B_d.T @ P @ B_d) @ (B_d.T @ P @ A_d)

    x_out, u_out = loop(x, x_ref, K, A_d, B_d, num_t)

    t = np.arange(num_t) * t_step
    fig, ax = plt.subplots(5, 1, figsize=(10, 11), sharex=True)

    ax[0].plot(t, x_out[:, 0], label="Yaw (rad)")
    ax[0].axhline(x_ref[0], color="r", linestyle="--", label="Yaw Ref")
    ax[0].set_ylabel("Yaw (rad)")
    ax[0].legend(loc="upper right")
    ax[0].grid(True)

    ax[1].plot(t, x_out[:, 1], color="tab:orange", label="Yaw Rate (rad/s)")
    ax[1].axhline(x_ref[1], color="r", linestyle="--")
    ax[1].set_ylabel("Yaw Rate (rad/s)")
    ax[1].legend(loc="upper right")
    ax[1].grid(True)

    ax[2].plot(t, x_out[:, 2], color="tab:green", label="Pitch (rad)")
    ax[2].axhline(x_ref[2], color="r", linestyle="--", label="Pitch Ref")
    ax[2].set_ylabel("Pitch (rad)")
    ax[2].legend(loc="upper right")
    ax[2].grid(True)

    ax[3].plot(t, x_out[:, 3], color="tab:purple", label="Pitch Rate (rad/s)")
    ax[3].axhline(x_ref[3], color="r", linestyle="--")
    ax[3].set_ylabel("Pitch Rate (rad/s)")
    ax[3].legend(loc="upper right")
    ax[3].grid(True)

    ax[4].plot(t, u_out[:, 0], label="Yaw Torque u_y (N*m)")
    ax[4].plot(t, u_out[:, 1], label="Pitch Torque u_p (N*m)")
    ax[4].set_ylabel("Torque (N*m)")
    ax[4].set_xlabel("Time (s)")
    ax[4].legend(loc="upper right")
    ax[4].grid(True)

    plt.tight_layout()
    if args.save_plot:
        from pathlib import Path
        out_file = Path(args.save_plot)
        out_file.parent.mkdir(parents=True, exist_ok=True)
        plt.savefig(out_file, dpi=200, bbox_inches="tight")
        print(f"Saved simulation plot to: {out_file.resolve()}")
    else:
        plt.show()


if __name__ == "__main__":
    main()