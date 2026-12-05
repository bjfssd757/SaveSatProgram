#include "ladrc2.h"

static inline float clamp(float val, float min_val, float max_val) {
    if (val > max_val) return max_val;
    if (val < min_val) return min_val;
    return val;
}

void ssp_ladrc2_init(ssp_ladrc2 *ctrl, float b0, float omega_c, float omega_o, float dt, float u_min, float u_max) {
    ctrl->b0 = b0;
    ctrl->omega_c = omega_c;
    ctrl->omega_o = omega_o;
    ctrl->dt = dt;
    ctrl->u_min = u_min;
    ctrl->u_max = u_max;
    ssp_ladrc2_reset(ctrl, 0.0f);
}

void ssp_ladrc2_reset(ssp_ladrc2 *ctrl, float initial_y) {
    ctrl->z1 = initial_y;
    ctrl->z2 = 0.0f;
    ctrl->z3 = 0.0f;
}

float ssp_ladrc2_update(ssp_ladrc2 *ctrl, float setpoint, float measurement) {
    return ssp_ladrc2_update_ff(ctrl, setpoint, 0.0f, 0.0f, measurement);
}

float ssp_ladrc2_update_ff(ssp_ladrc2 *ctrl, float setpoint, float d_setpoint, float dd_setpoint, float measurement) {
    const float beta1 = 3.0f * ctrl->omega_o;
    const float beta2 = 3.0f * ctrl->omega_o * ctrl->omega_o;
    const float beta3 = ctrl->omega_o * ctrl->omega_o * ctrl->omega_o;

    const float kp = ctrl->omega_c * ctrl->omega_c;
    const float kd = 2.0f * ctrl->omega_c;

    float u0 = kp * (setpoint - ctrl->z1) + kd * (d_setpoint - ctrl->z2) + dd_setpoint;
    float u = (u0 - ctrl->z3) / ctrl->b0;

    u = clamp(u, ctrl->u_min, ctrl->u_max);

    float err = measurement - ctrl->z1;
    float dz1 = ctrl->z2 + beta1 * err;
    float dz2 = ctrl->z3 + beta2 * err + ctrl->b0 * u;
    float dz3 = beta3 * err;

    ctrl->z1 += ctrl->dt * dz1;
    ctrl->z2 += ctrl->dt * dz2;
    ctrl->z3 += ctrl->dt * dz3;

    return u;
}
