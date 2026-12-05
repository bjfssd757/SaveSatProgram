#ifndef SSP_LADRC2_H
#define SSP_LADRC2_H

typedef struct {
    float b0;
    float omega_c;
    float omega_o;
    float dt;

    float u_min;
    float u_max;

    float z1;
    float z2;
    float z3;
} ssp_ladrc2;

void ssp_ladrc2_init(ssp_ladrc2 *ctrl, float b0, float omega_c, float omega_o, float dt, float u_min, float u_max);
void ssp_ladrc2_reset(ssp_ladrc2 *ctrl, float initial_y);
float ssp_ladrc2_update(ssp_ladrc2 *ctrl, float setpoint, float measurement);
float ssp_ladrc2_update_ff(ssp_ladrc2 *ctrl, float setpoint, float d_setpoint, float dd_setpoint, float measurement);

#endif // SSP_LADRC2_H
