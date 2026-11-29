# ESP32-CAM State-Space DLQR Gimbal Control System

Current Progress Video: 
https://github.com/user-attachments/assets/f7c5d072-e5f7-42a4-bd51-45d443644aed

*Demo: SM-S2309S tracking the on-chip DLQR reference trajectory (unloaded servo; model J assumes the ESP32-CAM board as payload). Loaded-payload test and system ID are on the roadmap.*


An embedded control systems and computer vision project implementing a **Discrete-Time Linear Quadratic Regulator (DLQR)** with **Zero-Order Hold (ZOH)** plant discretization on a **Freenove ESP32-WROVER CAM** microcontroller driving an **SM-S2309S** micro servo actuator.

The control pipeline synthesizes state-feedback gains in Python (`scipy.signal.cont2discrete` + `scipy.linalg.solve_discrete_are`), auto-generates 16-byte aligned C headers, and executes a fixed-rate $`200\text{ Hz}`$ ($`5\text{ ms}`$) state-space control and reference-generation loop on ESP32 Core 1 using **`esp-dsp`** matrix kernels alongside OV2640 camera streaming/tracking on Core 0.

---

## Project Status & Hardware Validation

| Subsystem | Current Status | Execution Target | Notes |
| :--- | :--- | :--- | :--- |
| **2-Axis ZOH Plant + DLQR Synthesis** | **Validated (Simulation & On-Chip Reference Model)** | Python (`SciPy`) & ESP32 Core 1 (`200 Hz`) | Full 4-state $`[\theta_y, \dot{\theta}_y, \theta_p, \dot{\theta}_p]^T`$ ZOH model and DLQR law run on-chip at $`200\text{ Hz}`$ |
| **Yaw Axis Physical Actuation** | **Validated on Hardware** | ESP32 `GPIO 13` (`50 Hz` 14-bit LEDC PWM) | Physical SM-S2309S servo tracks the simulated Yaw trajectory `x[0]` (or single-axis visual centroid feedback) |
| **OV2640 Camera Streaming & 2D Centroid** | **Validated on Hardware** | ESP32 Core 0 (`~25–28 FPS` QVGA) | Supports HTTP MJPEG streaming or grayscale spatial-moment centroid extraction |
| **Pitch Axis Physical Servo (`GPIO 14`)** | **Planned** | Simulated on-chip (`x[2]`, `x[3]`) | Second servo & 2-DOF pan-tilt CAD mount pending |
| **Empirical System ID & State Observer** | **Planned** | Offline Python ID $`\rightarrow`$ ESP32 Luenberger/Kalman | Current $`J`$ and $`b`$ are analytical estimates from geometry and datasheet limits |

---

## System Architecture & Pipeline

```text
┌────────────────────────────────────────────────────────────────────────────┐
│ 1. Offline Control Synthesis & Simulation (Python: NumPy / SciPy)          │
│    • Continuous state-space plant model (estimated J_y, J_p, b_y, b_p)     │
│    • Exact Zero-Order Hold (ZOH) discretization at dt = 5 ms (200 Hz)      │
│    • Discrete Algebraic Riccati Equation (DARE) -> Optimal Gain K_DLQR     │
└─────────────────────────────────────┬──────────────────────────────────────┘
                                      │  export_c_header.py
                                      ▼
┌────────────────────────────────────────────────────────────────────────────┐
│ 2. Auto-Generated C Header (gimbal_control_matrices.h)                     │
│    • 16-byte aligned (__attribute__((aligned(16)))) matrices:              │
│      GIMBAL_A_D (4x4), GIMBAL_B_D (4x2), GIMBAL_K_DLQR (2x4)               │
└─────────────────────────────────────┬──────────────────────────────────────┘
                                      │  ESP-IDF v6.1.1 Build
                                      ▼
┌────────────────────────────────────────────────────────────────────────────┐
│ 3. Dual-Core FreeRTOS Firmware (Freenove ESP32-WROVER CAM)                 │
│    • Core 0: OV2640 Camera Driver (HTTP MJPEG Stream / 2D Target Centroid) │
│    • Core 1: 200 Hz Fixed-Rate DLQR + ZOH Reference Model (esp-dsp)        │
│              + 50 Hz (14-bit High-Speed LEDC PWM) SM-S2309S Servo Driver   │
└────────────────────────────────────────────────────────────────────────────┘
```

---

## Mathematical Formulation & Engineering Assumptions

### 1. Continuous-Time State-Space Model
The 2-axis (Yaw & Pitch) gimbal dynamics are modeled as decoupled rotational rigid bodies with moments of inertia $`J_y, J_p`$ and viscous geartrain/back-EMF damping coefficients $`b_y, b_p`$:

$$
J_y \ddot{\theta}_y + b_y \dot{\theta}_y = \tau_y, \qquad J_p \ddot{\theta}_p + b_p \dot{\theta}_p = \tau_p
$$

Defining the state vector $`x \in \mathbb{R}^4`$ and control torque input vector $`u \in \mathbb{R}^2`$:

$$
x = \begin{bmatrix}
\theta_y \\
\dot{\theta}_y \\
\theta_p \\
\dot{\theta}_p
\end{bmatrix}, \qquad
u = \begin{bmatrix}
\tau_y \\
\tau_p
\end{bmatrix}
$$

gives the continuous-time Linear Time-Invariant (LTI) state-space system $`\dot{x}(t) = A x(t) + B u(t)`$:

$$
A = \begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & -\frac{b_y}{J_y} & 0 & 0 \\
0 & 0 & 0 & 1 \\
0 & 0 & 0 & -\frac{b_p}{J_p}
\end{bmatrix}, \qquad
B = \begin{bmatrix}
0 & 0 \\
\frac{1}{J_y} & 0 \\
0 & 0 \\
0 & \frac{1}{J_p}
\end{bmatrix}, \qquad
C = I_4, \qquad
D = 0_{4\times 2}
$$

#### Estimated Physical Parameters (Freenove ESP32-WROVER + SM-S2309S)
Rather than direct system-identification measurements, the plant parameters below are **first-principles analytical estimates** derived from the Freenove ESP32-WROVER CAM + breakout PCB geometry ($`m \approx 0.060\ \text{kg}`$, $`68\ \text{mm} \times 53\ \text{mm}`$ rectangular plate inertia $`J = \frac{1}{12}m(L^2 + W^2)`$ plus reflected gear inertia) and the SM-S2309S datasheet limits ($`5\ \text{V}`$ stall torque $`\tau_{\max} \approx 0.098\ \text{N}\cdot\text{m}`$, no-load speed $`\omega_{\max} \approx 8.73\ \text{rad/s}`$):
- **Estimated Yaw Inertia ($`J_y`$):** $`5.2 \times 10^{-5}\ \text{kg}\cdot\text{m}^2`$
- **Estimated Pitch Inertia ($`J_p`$):** $`1.8 \times 10^{-5}\ \text{kg}\cdot\text{m}^2`$
- **Estimated Viscous Damping ($`b_y, b_p`$):** $`0.0012\ \text{N}\cdot\text{m}\cdot\text{s/rad}`$, $`0.0006\ \text{N}\cdot\text{m}\cdot\text{s/rad}`$

---

### 2. Actuator Approximation, State Feedback & Multi-Rate Architecture
A key practical distinction exists between an idealized torque-driven DC gimbal motor and an off-the-shelf hobby servo like the **SM-S2309S**:

1. **Torque-Input Plant vs. Position-PWM Servo (Reference-Model Trajectory Shaping):**
   - The state-space plant takes torque $`u_k = [\tau_y, \tau_p]^T`$ as its input, whereas the SM-S2309S accepts a $`50\text{ Hz}`$ position PWM command ($`500\text{--}2400\ \mu\text{s}`$ mapping to $`[-\pi/2, +\pi/2]\ \text{rad}`$) and closes its own internal analog proportional loop around its gear-shaft potentiometer.
   - To bridge this without feeding raw step jumps into the servo's uncalibrated internal loop (which causes full-voltage bang-bang slamming and payload jerk), the ESP32 integrates the torque-driven ZOH reference plant $`x_{k+1} = A_d x_k + B_d u_k`$ on-chip at $`200\text{ Hz}`$ and forwards the resulting position state $`\theta_{y,k}`$ (`x[0]`) to the LEDC PWM driver at $`50\text{ Hz}`$ (every 4th control tick). Thus, the DLQR + ZOH state-space model acts as an **inertia-aware reference trajectory generator / outer loop** shaping the position command sent to the inner servo loop.
2. **Where the State Comes From (CV Centroid Position + $`200\text{ Hz}`$ ZOH Velocity/State Propagation):**
   - **Visual Position Error from CV ($`\sim 25\text{--}28\text{ Hz}`$):** The OV2640 grayscale spatial-moment centroid algorithm (`camera_driver_get_target()`) extracts the target's 2D pixel centroid $`(x_c, y_c)`$ and maps it through the camera field-of-view ($`60^\circ\ \text{H} \times 45^\circ\ \text{V}`$) into the measured target bearing angles $`(\theta_{y,\text{ref}}, \theta_{p,\text{ref}})`$.
   - **Angular Velocity ($`\dot{\theta}`$) & Inter-Frame State Propagation ($`200\text{ Hz}`$):** A single camera frame only yields angular position—not angular rate $`\dot{\theta}_y, \dot{\theta}_p`$—and updates $`\sim 8\times`$ slower than the $`200\text{ Hz}`$ ($`5\text{ ms}`$) control loop. Because the system has no onboard gyroscope (IMU), the $`200\text{ Hz}`$ control loop on Core 1 propagates the full 4-state vector $`x_k = [\theta_y, \dot{\theta}_y, \theta_p, \dot{\theta}_p]^T`$ between camera frames using the ZOH plant dynamics ($`x_{k+1} = A_d x_k + B_d u_k`$), providing both the velocity damping state $`\dot{\theta}_k`$ required by $`K_{\text{dlqr}}`$ and smooth inter-frame position interpolation for the servo.
   - **Next Evolution (Closed-Loop Observer):** Fusing the delayed $`25\text{ Hz}`$ CV position measurement directly into the state estimate via a discrete Luenberger/Kalman correction step $`\hat{x}_{k\mid k} = \hat{x}_{k\mid k-1} + L(y_{\text{cv},k} - C\hat{x}_{k\mid k-1})`$ (or finite-differencing consecutive CV centroids) is listed in the roadmap below.
3. **Why `esp-dsp` and 16-Byte Alignment on ESP32:**
   - A $`4 \times 4`$ matrix multiply at $`200\text{ Hz}`$ is computationally small, and the base ESP32 (`ESP32-D0WD-V3`, Xtensa LX6) uses hardware FPU loop instructions rather than the 128-bit PIE SIMD instructions found on the ESP32-S3. Using `esp-dsp` (`dspm_mult_f32`, `dsps_sub_f32`) with 16-byte aligned arrays (`__attribute__((aligned(16)))`) keeps the linear algebra portable across both ESP32 (`ae32` FPU assembly) and ESP32-S3 (`aes3` SIMD assembly) targets while eliminating manual nested loops.

---

### 3. Exact Zero-Order Hold (ZOH) Discretization
Because a forward Euler approximation ($`x_{k+1} = x_k + \Delta t \dot{x}_k`$) introduces numerical integration drift and becomes unstable for low-inertia axes when $`\lvert\lambda_{\max}\rvert \Delta t > 2`$, the continuous plant is discretized **exactly** over the MCU sample period $`\Delta t = 0.005\ \text{s}`$ ($`200\text{ Hz}`$) assuming Zero-Order Hold on $`u_k`$:

$$
x_{k+1} = A_d x_k + B_d u_k
$$

where:

$$
A_d = e^{A \Delta t} = \begin{bmatrix}
1 & 4.7254 \times 10^{-3} & 0 & 0 \\
0 & 0.89103 & 0 & 0 \\
0 & 0 & 1 & 4.6114 \times 10^{-3} \\
0 & 0 & 0 & 0.84648
\end{bmatrix}
$$

$$
B_d = \left(\int_0^{\Delta t} e^{A \tau} d\tau\right) B = \begin{bmatrix}
0.22882 & 0 \\
90.873 & 0 \\
0 & 0.64697 \\
0 & 255.864
\end{bmatrix}
$$

---

### 4. Discrete-Time LQR (DLQR) Optimal Control Synthesis
To drive the gimbal state $`x_k`$ to a target reference state $`x_{\text{ref}} = [\theta_{y,\text{ref}},\ 0,\ \theta_{p,\text{ref}},\ 0]^T`$ while respecting the SM-S2309S stall torque limit ($`\pm 0.098\ \text{N}\cdot\text{m}`$), we minimize the infinite-horizon discrete quadratic cost functional:

$$
J_{\text{LQR}} = \sum_{k=0}^{\infty} \left( (x_k - x_{\text{ref}})^T Q (x_k - x_{\text{ref}}) + u_k^T R u_k \right)
$$

with state and control penalty matrices tuned empirically starting from Bryson's rule to keep peak step torques below $`\tau_{\max}`$:

$$
Q = \text{diag}(25.0,\ 0.02,\ 25.0,\ 0.02), \qquad R = \text{diag}(5000.0,\ 5000.0)
$$

Solving the **Discrete Algebraic Riccati Equation (DARE)**:

$$
P = A_d^T P A_d - (A_d^T P B_d)(R + B_d^T P B_d)^{-1}(B_d^T P A_d) + Q
$$

yields the discrete-time state-feedback gain matrix $`K_{\text{dlqr}} = (R + B_d^T P B_d)^{-1}(B_d^T P A_d)`$:

$$
K_{\text{dlqr}} = \begin{bmatrix}
0.066251 & 0.0028512 & 0 & 0 \\
0 & 0 & 0.062085 & 0.0021449
\end{bmatrix}
$$

and the fixed-rate feedback control law executed at $`200\text{ Hz}`$ on the ESP32:

$$
u_k = \text{sat}_{\pm \tau_{\max}}\!\left( -K_{\text{dlqr}} (x_k - x_{\text{ref}}) \right)
$$

---

## Simulation Convergence Results

Using the default initial state $`x_0 = [\pi/3\ \text{rad},\ -\pi/8\ \text{rad/s},\ \pi/2\ \text{rad},\ \pi/10\ \text{rad/s}]^T`$ and target reference state $`x_{\text{ref}} = [\pi/6\ \text{rad},\ 0,\ -\pi/12\ \text{rad},\ 0]^T`$, the ZOH + DLQR controller produces a well-damped response that settles within $`< 0.25\ \text{s}`$ while keeping Yaw actuator torque inside the SM-S2309S servo's $`0.098\ \text{N}\cdot\text{m}`$ stall limit:

![DLQR Simulation Convergence](docs/dlqr_convergence.png)

### Closed-Loop Performance Metrics ($`A_{\text{cl}} = A_d - B_d K_{\text{dlqr}}`$)

| Metric | Yaw Axis ($`J_y = 5.2 \times 10^{-5}\ \text{kg}\cdot\text{m}^2`$) | Pitch Axis ($`J_p = 1.8 \times 10^{-5}\ \text{kg}\cdot\text{m}^2`$) |
| :--- | :--- | :--- |
| **Initial $`\rightarrow`$ Target Angle** | $`+60.0^\circ \rightarrow +30.0^\circ`$ ($`\Delta \theta_y = -0.524\ \text{rad}`$) | $`+90.0^\circ \rightarrow -15.0^\circ`$ ($`\Delta \theta_p = -1.833\ \text{rad}`$) |
| **Discrete Closed-Loop Poles ($`z`$)** | $`0.7689 \pm 0.1456j`$ ($`\lvert z \rvert = 0.7826`$) | $`0.6285 \pm 0.2966j`$ ($`\lvert z \rvert = 0.6949`$) |
| **Equivalent Damping Ratio ($`\zeta`$)** | $`\zeta_y \approx 0.793`$ (well-damped) | $`\zeta_p \approx 0.635`$ (well-damped) |
| **2% Settling Time ($`T_s`$)** | **$`0.165\ \text{s}`$** ($`33`$ steps @ $`200\text{ Hz}`$) | **$`0.095\ \text{s}`$** ($`19`$ steps @ $`200\text{ Hz}`$) |
| **Percentage Overshoot (%OS)** | **$`1.65\%`$** | **$`7.52\%`$** |
| **Peak Control Torque ($`\lVert u \rVert_\infty`$)** | **$`0.0336\ \text{N}\cdot\text{m}`$** ($`34\%`$ of $`\tau_{\max}`$) | **$`0.1145\ \text{N}\cdot\text{m}`$** (clipped to $`0.098\ \text{N}\cdot\text{m}`$ on MCU) |

---

## Repository Structure

```text
gimbal-mcu/
├── docs/
│   └── dlqr_convergence.png             # ZOH + DLQR convergence & torque response plot
├── simulation/
│   ├── gimbal_sim.py                    # CLI simulator (ZOH + DLQR) with argparse & matplotlib
│   └── export_c_header.py               # Synthesizes & exports 16-byte aligned C matrices
└── firmware/
    ├── CMakeLists.txt                   # Top-level ESP-IDF v6.1.1 project configuration
    ├── sdkconfig.defaults               # 240 MHz CPU, 4 MB Flash, PSRAM, 1000 Hz FreeRTOS tick
    └── main/
        ├── CMakeLists.txt               # Modular component registration
        ├── idf_component.yml            # Dependencies: espressif/esp-dsp & espressif/esp32-camera
        ├── gimbal_control_matrices.h    # Auto-generated A_d, B_d, C_d, D_d, K_dlqr header
        ├── gimbal_controller.h / .c     # esp-dsp DLQR + ZOH state-space reference step
        ├── servo_driver.h / .c          # 50 Hz 14-bit High-Speed LEDC PWM driver for SM-S2309S
        ├── camera_driver.h / .c         # OV2640 Camera driver (HTTP MJPEG stream & 2D centroid tracker)
        └── main.c                       # Dual-core FreeRTOS task orchestration
```

---

## Quick Start

### 1. Run the Python State-Space Simulator & Export Firmware Matrices
```powershell
# Run the simulation with default initial/target angles
python simulation/gimbal_sim.py

# Run with custom initial states, reference angles, or LQR weights
python simulation/gimbal_sim.py --x0 1.047 -0.393 1.571 0.314 --xref 0.524 0.0 -0.262 0.0 --steps 400

# Regenerate the 16-byte aligned C header for ESP-IDF
python simulation/export_c_header.py --out firmware/main/gimbal_control_matrices.h
```

### 2. Build & Flash the ESP-IDF Firmware
Create `firmware/main/wifi_credentials.h` (git-ignored) with your 2.4 GHz Wi-Fi credentials:
```c
#pragma once
#define WIFI_SSID "YOUR_WIFI_SSID"
#define WIFI_PASS "YOUR_WIFI_PASSWORD"
```

Then build and flash to the Freenove ESP32-WROVER CAM:
```powershell
cd firmware
idf.py set-target esp32
idf.py -p COM5 build flash monitor
```

---

## Future Roadmap
- **System Identification & PD Baseline Comparison:** Fit empirical effective inertia $`J`$, damping $`b`$, and servo actuator lag time constant $`\tau_s`$ from logged step-response data, and overlay closed-loop DLQR tracking against a standard PD baseline.
- **Discrete State Observer (Kalman / Luenberger Filter):** Estimate true angular velocity $`\dot{\theta}`$ from multi-rate ($`\sim 25\text{ Hz}`$) delayed camera bearing measurements (or an analog servo wiper tap / external IMU) to replace open-loop ZOH state propagation between frames.
- **Full 2-Axis Pan-Tilt Servo Deployment & CAD Enclosure:** Integrate a second micro servo on `GPIO 14` (`LEDC_CHANNEL_3`) to physically actuate the Pitch state `x[2]` and house the electronics in a custom 3D-printed 2-DOF gimbal mount.
