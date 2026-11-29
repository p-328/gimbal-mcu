#include "gimbal_controller.h"
#include <string.h>
#include "esp_dsp.h"

void gimbal_controller_init(gimbal_controller_t *ctrl, float max_torque_nm)
{
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->max_torque_nm = max_torque_nm;
}

void gimbal_controller_set_ref(gimbal_controller_t *ctrl, float yaw_ref_rad, float pitch_ref_rad)
{
    ctrl->x_ref[0] = yaw_ref_rad;
    ctrl->x_ref[1] = 0.0f;
    ctrl->x_ref[2] = pitch_ref_rad;
    ctrl->x_ref[3] = 0.0f;
}

void gimbal_controller_step(gimbal_controller_t *ctrl)
{
    float neg_err[GIMBAL_NUM_STATES] __attribute__((aligned(16)));
    float ax[GIMBAL_NUM_STATES]      __attribute__((aligned(16)));
    float bu[GIMBAL_NUM_STATES]      __attribute__((aligned(16)));

    /* 1. neg_err = x_ref - x  (so that u = K * (x_ref - x) = -K * (x - x_ref)) */
    dsps_sub_f32(ctrl->x_ref, ctrl->x, neg_err, GIMBAL_NUM_STATES, 1, 1, 1);

    /* 2. u (2x1) = GIMBAL_K_DLQR (2x4) * neg_err (4x1) via esp-dsp hardware acceleration */
    dspm_mult_f32((const float *)GIMBAL_K_DLQR, neg_err, ctrl->u,
                  GIMBAL_NUM_INPUTS, GIMBAL_NUM_STATES, 1);

    /* 3. Actuator torque saturation */
    if (ctrl->max_torque_nm > 0.0f) {
        for (int i = 0; i < GIMBAL_NUM_INPUTS; ++i) {
            if (ctrl->u[i] > ctrl->max_torque_nm) {
                ctrl->u[i] = ctrl->max_torque_nm;
            } else if (ctrl->u[i] < -ctrl->max_torque_nm) {
                ctrl->u[i] = -ctrl->max_torque_nm;
            }
        }
    }

    /* 4. ZOH State-Space Plant Update: x[k+1] = A_D * x[k] + B_D * u[k] */
    dspm_mult_f32((const float *)GIMBAL_A_D, ctrl->x, ax,
                  GIMBAL_NUM_STATES, GIMBAL_NUM_STATES, 1);
    dspm_mult_f32((const float *)GIMBAL_B_D, ctrl->u, bu,
                  GIMBAL_NUM_STATES, GIMBAL_NUM_INPUTS, 1);
    dsps_add_f32(ax, bu, ctrl->x, GIMBAL_NUM_STATES, 1, 1, 1);
}
