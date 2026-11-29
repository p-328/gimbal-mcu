#ifndef GIMBAL_CONTROLLER_H
#define GIMBAL_CONTROLLER_H

#include "gimbal_control_matrices.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Gimbal state-space controller & HIL plant instance.
 */
typedef struct {
    float x[GIMBAL_NUM_STATES]     __attribute__((aligned(16))); /* [yaw, yaw_rate, pitch, pitch_rate] */
    float x_ref[GIMBAL_NUM_STATES] __attribute__((aligned(16))); /* Target reference state */
    float u[GIMBAL_NUM_INPUTS]     __attribute__((aligned(16))); /* Control torques [u_yaw, u_pitch] */
    float max_torque_nm;                                         /* Actuator torque saturation limit */
} gimbal_controller_t;

/**
 * @brief Initialize the gimbal state-space controller and plant state.
 *
 * @param ctrl Pointer to controller state struct
 * @param max_torque_nm Symmetric motor torque saturation limit in N*m (e.g., 0.15f)
 */
void gimbal_controller_init(gimbal_controller_t *ctrl, float max_torque_nm);

/**
 * @brief Update the target reference angles (in radians) for Yaw and Pitch.
 */
void gimbal_controller_set_ref(gimbal_controller_t *ctrl, float yaw_ref_rad, float pitch_ref_rad);

/**
 * @brief Execute one discrete-time (dt = 5 ms) DLQR control + ZOH plant step using esp-dsp.
 *        1. Computes u[k] = -K_DLQR * (x[k] - x_ref[k])
 *        2. Applies actuator torque saturation [-max_torque_nm, +max_torque_nm]
 *        3. Advances plant physics: x[k+1] = A_D * x[k] + B_D * u[k]
 */
void gimbal_controller_step(gimbal_controller_t *ctrl);

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_CONTROLLER_H */
