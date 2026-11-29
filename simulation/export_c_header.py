import argparse
from pathlib import Path
import numpy as np
from scipy import signal, linalg


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Synthesize discrete-time ZOH gimbal matrices and DLQR gain, and export to a C/C++ header."
    )
    parser.add_argument(
        "--out", type=str, default="firmware/main/gimbal_control_matrices.h",
        help="Output path for the generated C/C++ header file (default: firmware/main/gimbal_control_matrices.h)"
    )
    parser.add_argument(
        "--dt", type=float, default=0.005,
        help="MCU control loop sample time in seconds (default: 0.005)"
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
        "--ctype", type=str, choices=["float", "double"], default="float",
        help="C floating-point type for exported matrices (default: float for MCU FPU)"
    )
    return parser.parse_args()


def format_c_matrix(name: str, mat: np.ndarray, ctype: str, comment: str) -> str:
    rows, cols = mat.shape
    suffix = "f" if ctype == "float" else ""
    lines = [
        f"/* {comment} ({rows}x{cols}, 16-byte aligned for esp-dsp SIMD) */",
        f"static const {ctype} {name}[{rows}][{cols}] __attribute__((aligned(16))) = {{"
    ]
    for r in range(rows):
        row_vals = ", ".join(f"{val: .8e}{suffix}" for val in mat[r])
        comma = "," if r < rows - 1 else ""
        lines.append(f"    {{ {row_vals} }}{comma}")
    lines.append("};\n")
    return "\n".join(lines)


def generate_header(
    dt: float,
    J_y: float,
    J_p: float,
    b_y: float,
    b_p: float,
    q_diag: list[float],
    r_diag: list[float],
    A_d: np.ndarray,
    B_d: np.ndarray,
    C_d: np.ndarray,
    D_d: np.ndarray,
    K_dlqr: np.ndarray,
    ctype: str
) -> str:
    suffix = "f" if ctype == "float" else ""
    header = [
        "/**",
        " * @file gimbal_control_matrices.h",
        " * @brief Auto-generated Discrete-Time State-Space (ZOH) & DLQR Gain Matrices",
        " *",
        f" * Sample Period (dt) : {dt} s ({1.0 / dt:.1f} Hz)",
        f" * Inertia (J_y, J_p) : [{J_y}, {J_p}] kg*m^2",
        f" * Damping (b_y, b_p) : [{b_y}, {b_p}] N*m*s/rad",
        f" * LQR Q diagonal     : {q_diag}",
        f" * LQR R diagonal     : {r_diag}",
        " *",
        " * State vector x [4x1]: [yaw (rad), yaw_rate (rad/s), pitch (rad), pitch_rate (rad/s)]^T",
        " * Input vector u [2x1]: [tau_yaw (N*m), tau_pitch (N*m)]^T",
        " * Control law         : u[k] = -K_DLQR * (x[k] - x_ref[k])",
        " * State update (ZOH)  : x[k+1] = A_D * x[k] + B_D * u[k]",
        " */",
        "",
        "#ifndef GIMBAL_CONTROL_MATRICES_H",
        "#define GIMBAL_CONTROL_MATRICES_H",
        "",
        "#ifdef __cplusplus",
        'extern "C" {',
        "#endif",
        "",
        "#define GIMBAL_NUM_STATES  4",
        "#define GIMBAL_NUM_INPUTS  2",
        "#define GIMBAL_NUM_OUTPUTS 4",
        f"#define GIMBAL_DT          ({dt:.8e}{suffix})",
        "",
        format_c_matrix("GIMBAL_K_DLQR", K_dlqr, ctype, "Optimal Discrete-Time LQR Gain Matrix K_d"),
        format_c_matrix("GIMBAL_A_D", A_d, ctype, "Discrete-Time State Transition Matrix A_d (ZOH)"),
        format_c_matrix("GIMBAL_B_D", B_d, ctype, "Discrete-Time Input Matrix B_d (ZOH)"),
        format_c_matrix("GIMBAL_C_D", C_d, ctype, "Output Observation Matrix C_d"),
        format_c_matrix("GIMBAL_D_D", D_d, ctype, "Feedthrough Matrix D_d"),
        "#ifdef __cplusplus",
        "}",
        "#endif",
        "",
        "#endif /* GIMBAL_CONTROL_MATRICES_H */",
        ""
    ]
    return "\n".join(header)


def main() -> None:
    args = parse_args()

    dt = args.dt
    J_y, J_p = args.inertia
    b_y, b_p = args.damping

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

    # Zero-Order Hold Discretization
    A_d, B_d, C_d, D_d, _ = signal.cont2discrete((A, B, C, D), dt, method="zoh")

    # Discrete-Time LQR Synthesis
    Q = np.diag(args.q_diag)
    R = np.diag(args.r_diag)
    P = linalg.solve_discrete_are(A_d, B_d, Q, R)
    K_dlqr = np.linalg.inv(R + B_d.T @ P @ B_d) @ (B_d.T @ P @ A_d)

    header_content = generate_header(
        dt=dt,
        J_y=J_y,
        J_p=J_p,
        b_y=b_y,
        b_p=b_p,
        q_diag=args.q_diag,
        r_diag=args.r_diag,
        A_d=A_d,
        B_d=B_d,
        C_d=C_d,
        D_d=D_d,
        K_dlqr=K_dlqr,
        ctype=args.ctype
    )

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(header_content, encoding="utf-8")
    print(f"Exported C/C++ header to: {out_path.resolve()}")


if __name__ == "__main__":
    main()
