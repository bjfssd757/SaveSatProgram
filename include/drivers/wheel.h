#ifndef SSP_DRIVERS_WHEEL_H
#define SSP_DRIVERS_WHEEL_H

#include "utils.h"

ssp_vector3 ssp_drv_whl_current_torque(void);
void ssp_drv_whl_set_torque(ssp_vector3 value);
void ssp_drv_whl_set_torque_one(int wheel_idx, float value);
int ssp_drv_whl_max_torque(void);
void ssp_drv_whl_enable(int wheel_idx);
void ssp_drv_whl_disable(int wheel_idx);
int ssp_drv_whl_get_idx_by_axis(ssp_axis axis);
ssp_axis ssp_drv_whl_get_axis_by_idx(int idx);

#endif // SSP_DRIVERS_WHEEL_H