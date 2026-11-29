# ESP32-CAM State-Space DLQR Gimbal Control System

An embedded control systems and computer vision project implementing a **Discrete-Time Linear Quadratic Regulator (DLQR)** with **Zero-Order Hold (ZOH)** plant discretization on a **Freenove ESP32-WROVER CAM** microcontroller driving an **SM-S2309S** micro servo actuator.

The control pipeline synthesizes optimal state-feedback gains in Python (`scipy.signal.cont2discrete` + `scipy.linalg.solve_discrete_are`), auto-generates 16-byte SIMD-aligned C headers, and executes the $200\text{ Hz}$ ($5\text{ ms}$) real-time state-space control loop on ESP32 Core 1 using hardware-accelerated **`esp-dsp`** matrix operations alongside live OV2640 camera streaming/tracking on Core 0.

---

## System Architecture & Pipeline

```text
┌────────────────────────────────────────────────────────────────────────────┐
│ 1. Offline Control Synthesis & Simulation (Python: NumPy / SciPy)          │
│    • Continuous state-space plant model (J_y, J_p, b_y, b_p)               │
│    • Exact Zero-Order Hold (ZOH) discretization at dt = 5 ms (200 Hz)      │
│    • Discrete Algebraic Riccati Equation (DARE) -> Optimal Gain K_DLQR     │
└─────────────────────────────────────┬──────────────────────────────────────┘
                                      │  export_c_header.py
                                      ▼
┌────────────────────────────────────────────────────────────────────────────┐
│ 2. Auto-Generated SIMD-Aligned C Header (gimbal_control_matrices.h)        │
│    • 16-byte aligned (__attribute__((aligned(16)))) matrices:              │
│      GIMBAL_A_D (4x4), GIMBAL_B_D (4x2), GIMBAL_K_DLQR (2x4)               │
└─────────────────────────────────────┬──────────────────────────────────────┘
                                      │  ESP-IDF v6.1.1 Build
                                      ▼
┌────────────────────────────────────────────────────────────────────────────┐
│ 3. Dual-Core FreeRTOS Firmware (Freenove ESP32-WROVER CAM)                 │
│    • Core 0: OV2640 Camera Driver (HTTP MJPEG Stream / 2D Target Centroid) │
│    • Core 1: 200 Hz Hard-Real-Time DLQR Loop (esp-dsp dspm_mult_f32)       │
│              + 50 Hz (14-bit High-Speed LEDC PWM) SM-S2309S Servo Driver   │
└────────────────────────────────────────────────────────────────────────────┘
```

---

## Mathematical Formulation & Control Theory

### 1. Continuous-Time State-Space Model
The 2-axis (Yaw & Pitch) gimbal dynamics are modeled as decoupled rotational rigid bodies with moments of inertia $J_y, J_p$ and viscous geartrain/back-EMF damping coefficients $b_y, b_p$:

$$J_y \ddot{\theta}_y + b_y \dot{\theta}_y = \tau_y, \qquad J_p \ddot{\theta}_p + b_p \dot{\theta}_p = \tau_p$$

Defining the state vector $x \in \mathbb{R}^4$ and control torque input vector $u \in \mathbb{R}^2$:

$$x = \begin{bmatrix} \theta_y \\ \dot{\theta}_y \\ \theta_p \\ \dot{\theta}_p \end{bmatrix}, \qquad u = \begin{bmatrix} \tau_y \\ \tau_p \end{bmatrix}$$

gives the continuous-time Linear Time-Invariant (LTI) state-space system $\dot{x}(t) = A x(t) + B u(t)$:

$$A = \begin{bmatrix} 0 & 1 & 0 & 0 \\ 0 & -\frac{b_y}{J_y} & 0 & 0 \\ 0 & 0 & 0 & 1 \\ 0 & 0 & 0 & -\frac{b_p}{J_p} \end{bmatrix}, \qquad B = \begin{bmatrix} 0 & 0 \\ \frac{1}{J_y} & 0 \\ 0 & 0 \\ 0 & \frac{1}{J_p} \end{bmatrix}, \qquad C = I_4, \qquad D = 0_{4\times 2}$$

#### Physical Hardware Parameters (Freenove ESP32-WROVER + SM-S2309S)
Modeling the Freenove ESP32-WROVER CAM assembly ($m \approx 0.060\ \text{kg}$, $68\ \text{mm} \times 53\ \text{mm}$) mounted on the SM-S2309S servo horn ($5\ \text{V}$ stall torque $\tau_{\max} \approx 0.098\ \text{N}\cdot\text{m}$, no-load speed $\omega_{\max} \approx 8.73\ \text{rad/s}$):
- **Yaw Inertia ($J_y$):** $5.2 \times 10^{-5}\ \text{kg}\cdot\text{m}^2$
- **Pitch Inertia ($J_p$):** $1.8 \times 10^{-5}\ \text{kg}\cdot\text{m}^2$
- **Viscous Damping ($b_y, b_p$):** $0.0012\ \text{N}\cdot\text{m}\cdot\text{s/rad}$, $0.0006\ \text{N}\cdot\text{m}\cdot\text{s/rad}$

---

### 2. Exact Zero-Order Hold (ZOH) Discretization
Because a forward Euler approximation ($x_{k+1} = x_k + \Delta t \dot{x}_k$) introduces numerical integration drift and becomes unstable for low-inertia axes when $|\lambda_{\max}| \Delta t > 2$, the continuous plant is discretized **exactly** over the MCU sample period $\Delta t = 0.005\ \text{s}$ ($200\text{ Hz}$) assuming Zero-Order Hold on the actuator command $u_k$:

$$x_{k+1} = A_d x_k + B_d u_k$$

where:

$$A_d = e^{A \Delta t} = \begin{bmatrix} 1 & 4.7254 \times 10^{-3} & 0 & 0 \\ 0 & 0.89103 & 0 & 0 \\ 0 & 0 & 1 & 4.6114 \times 10^{-3} \\ 0 & 0 & 0 & 0.84648 \end{bmatrix}, \qquad B_d = \left(\int_0^{\Delta t} e^{A \tau} d\tau\right) B = \begin{bmatrix} 0.22882 & 0 \\ 90.873 & 0 \\ 0 & 0.64697 \\ 0 & 255.864 \end{bmatrix}$$

---

### 3. Discrete-Time LQR (DLQR) Optimal Control Synthesis
To drive the gimbal state $x_k$ to a target reference state $x_{\text{ref}} = [\theta_{y,\text{ref}},\ 0,\ \theta_{p,\text{ref}},\ 0]^T$ while respecting the SM-S2309S stall torque limit ($\pm 0.098\ \text{N}\cdot\text{m}$), we minimize the infinite-horizon discrete quadratic cost functional:

$$J_{\text{LQR}} = \sum_{k=0}^{\infty} \left( (x_k - x_{\text{ref}})^T Q (x_k - x_{\text{ref}}) + u_k^T R u_k \right)$$

with state and control penalty matrices scaled via Bryson's rule:

$$Q = \text{diag}(25.0,\ 0.02,\ 25.0,\ 0.02), \qquad R = \text{diag}(5000.0,\ 5000.0)$$

Solving the **Discrete Algebraic Riccati Equation (DARE)**:

$$P = A_d^T P A_d - (A_d^T P B_d)(R + B_d^T P B_d)^{-1}(B_d^T P A_d) + Q$$

yields the optimal discrete-time state-feedback gain matrix $K_{\text{dlqr}} = (R + B_d^T P B_d)^{-1}(B_d^T P A_d)$:

$$K_{\text{dlqr}} = \begin{bmatrix} 0.066251 & 0.0028512 & 0 & 0 \\ 0 & 0 & 0.062085 & 0.0021449 \end{bmatrix}$$

and the real-time feedback control law executed at $200\text{ Hz}$ on the ESP32:

$$u_k = \text{sat}_{\pm \tau_{\max}}\!\left( -K_{\text{dlqr}} (x_k - x_{\text{ref}}) \right)$$

---

## Simulation Convergence Results

Using the default initial state $x_0 = [\pi/3\ \text{rad},\ -\pi/8\ \text{rad/s},\ \pi/2\ \text{rad},\ \pi/10\ \text{rad/s}]^T$ and target reference state $x_{\text{ref}} = [\pi/6\ \text{rad},\ 0,\ -\pi/12\ \text{rad},\ 0]^T$, the ZOH + DLQR controller achieves critically damped convergence in $< 0.35\ \text{s}$ while keeping peak actuator torque within the SM-S2309S servo's $0.098\ \text{N}\cdot\text{m}$ limit:

![DLQR Simulation Convergence](docs/dlqr_convergence.png)

---

## Repository Structure

```text
gimbal-mcu-project/
├── docs/
│   └── dlqr_convergence.png             # ZOH + DLQR convergence & torque response plot
├── simulation/
│   ├── gimbal_sim.py                    # CLI simulator (ZOH + DLQR) with argparse & matplotlib
│   └── export_c_header.py               # Synthesizes & exports 16-byte SIMD-aligned C matrices
└── firmware/
    ├── CMakeLists.txt                   # Top-level ESP-IDF v6.1.1 project configuration
    ├── sdkconfig.defaults               # 240 MHz CPU, 4 MB Flash, PSRAM, 1000 Hz FreeRTOS tick
    └── main/
        ├── CMakeLists.txt               # Modular component registration
        ├── idf_component.yml            # Dependencies: espressif/esp-dsp & espressif/esp32-camera
        ├── gimbal_control_matrices.h    # Auto-generated A_d, B_d, C_d, D_d, K_dlqr header
        ├── gimbal_controller.h / .c     # Hardware-accelerated esp-dsp DLQR + ZOH state-space step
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
- **Full 2-Axis Pan-Tilt Servo Deployment:** Integrate a second micro servo on `GPIO 14` (`LEDC_CHANNEL_3`) to physically actuate the Pitch state $x[2]$ alongside the existing Yaw servo on `GPIO 13`.
- **Custom 3D-Printed CAD Gimbal Enclosure:** Design a 2-DOF pan-tilt mechanical housing and slip-ring/cable-relief mount for the Freenove ESP32-WROVER CAM and dual servos.
