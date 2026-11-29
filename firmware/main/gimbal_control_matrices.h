/**
 * @file gimbal_control_matrices.h
 * @brief Auto-generated Discrete-Time State-Space (ZOH) & DLQR Gain Matrices
 *
 * Sample Period (dt) : 0.005 s (200.0 Hz)
 * Inertia (J_y, J_p) : [5.2e-05, 1.8e-05] kg*m^2 (Freenove ESP32-WROVER Breakout + SM-S2309S)
 * Damping (b_y, b_p) : [0.0012, 0.0006] N*m*s/rad (SM-S2309S geartrain & back-EMF damping)
 * LQR Q diagonal     : [25.0, 0.02, 25.0, 0.02]
 * LQR R diagonal     : [5000.0, 5000.0]
 *
 * State vector x [4x1]: [yaw (rad), yaw_rate (rad/s), pitch (rad), pitch_rate (rad/s)]^T
 * Input vector u [2x1]: [tau_yaw (N*m), tau_pitch (N*m)]^T
 * Control law         : u[k] = -K_DLQR * (x[k] - x_ref[k])
 * State update (ZOH)  : x[k+1] = A_D * x[k] + B_D * u[k]
 */

#ifndef GIMBAL_CONTROL_MATRICES_H
#define GIMBAL_CONTROL_MATRICES_H

#ifdef __cplusplus
extern "C" {
#endif

#define GIMBAL_NUM_STATES  4
#define GIMBAL_NUM_INPUTS  2
#define GIMBAL_NUM_OUTPUTS 4
#define GIMBAL_DT          (5.00000000e-03f)

/* Optimal Discrete-Time LQR Gain Matrix K_d (2x4, 16-byte aligned for esp-dsp SIMD) */
static const float GIMBAL_K_DLQR[2][4] __attribute__((aligned(16))) = {
    {  6.62511428e-02f,  2.85116220e-03f,  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f,  6.20846910e-02f,  2.14492461e-03f }
};

/* Discrete-Time State Transition Matrix A_d (ZOH) (4x4, 16-byte aligned for esp-dsp SIMD) */
static const float GIMBAL_A_D[4][4] __attribute__((aligned(16))) = {
    {  1.00000000e+00f,  4.72541377e-03f,  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  8.91029354e-01f,  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f,  1.00000000e+00f,  4.61142312e-03f },
    {  0.00000000e+00f,  0.00000000e+00f,  0.00000000e+00f,  8.46481725e-01f }
};

/* Discrete-Time Input Matrix B_d (ZOH) (4x2, 16-byte aligned for esp-dsp SIMD) */
static const float GIMBAL_B_D[4][2] __attribute__((aligned(16))) = {
    {  2.28822019e-01f,  0.00000000e+00f },
    {  9.08733456e+01f,  0.00000000e+00f },
    {  0.00000000e+00f,  6.46970281e-01f },
    {  0.00000000e+00f,  2.55863792e+02f }
};

/* Output Observation Matrix C_d (4x4, 16-byte aligned for esp-dsp SIMD) */
static const float GIMBAL_C_D[4][4] __attribute__((aligned(16))) = {
    {  1.00000000e+00f,  0.00000000e+00f,  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  1.00000000e+00f,  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f,  1.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f,  0.00000000e+00f,  1.00000000e+00f }
};

/* Feedthrough Matrix D_d (4x2, 16-byte aligned for esp-dsp SIMD) */
static const float GIMBAL_D_D[4][2] __attribute__((aligned(16))) = {
    {  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f }
};

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_CONTROL_MATRICES_H */
