/**
 * @file gimbal_control_matrices.h
 * @brief Auto-generated Discrete-Time State-Space (ZOH) & DLQR Gain Matrices
 *
 * Sample Period (dt) : 0.005 s (200.0 Hz)
 * Inertia (J_y, J_p) : [0.0045, 0.0018] kg*m^2
 * Damping (b_y, b_p) : [0.015, 0.008] N*m*s/rad
 * LQR Q diagonal     : [50.0, 0.5, 50.0, 0.5]
 * LQR R diagonal     : [100.0, 100.0]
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

/* Optimal Discrete-Time LQR Gain Matrix K_d (2x4) */
static const float GIMBAL_K_DLQR[2][4] = {
    {  6.71639791e-01f,  8.89629565e-02f, -5.59180436e-16f, -1.21556043e-16f },
    { -1.03313752e-15f, -3.03822183e-16f,  6.33528950e-01f,  7.18133204e-02f }
};

/* Discrete-Time State Transition Matrix A_d (ZOH) (4x4) */
static const float GIMBAL_A_D[4][4] = {
    {  1.00000000e+00f,  4.95856385e-03f,  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  9.83471454e-01f,  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f,  1.00000000e+00f,  4.94485369e-03f },
    {  0.00000000e+00f,  0.00000000e+00f,  0.00000000e+00f,  9.78022872e-01f }
};

/* Discrete-Time Input Matrix B_d (ZOH) (4x2) */
static const float GIMBAL_B_D[4][2] = {
    {  2.76240977e-03f,  0.00000000e+00f },
    {  1.10190308e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  6.89328863e-03f },
    {  0.00000000e+00f,  2.74714094e+00f }
};

/* Output Observation Matrix C_d (4x4) */
static const float GIMBAL_C_D[4][4] = {
    {  1.00000000e+00f,  0.00000000e+00f,  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  1.00000000e+00f,  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f,  1.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f,  0.00000000e+00f,  1.00000000e+00f }
};

/* Feedthrough Matrix D_d (4x2) */
static const float GIMBAL_D_D[4][2] = {
    {  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f },
    {  0.00000000e+00f,  0.00000000e+00f }
};

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_CONTROL_MATRICES_H */
