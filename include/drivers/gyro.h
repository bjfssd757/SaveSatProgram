#ifndef SSP_DRIVERS_GYRO_H
#define SSP_DRIVERS_GYRO_H

#include "utils.h"

// read data from gyros
ssp_quaternion ssp_drv_gyro_read(void);
void ssp_drv_gyro_enable(int gyro_idx);
void ssp_drv_gyro_disable(int gyro_idx);
int ssp_drv_gyro_get_idx_by_axis(ssp_axis axis);
ssp_axis ssp_drv_gyro_get_axis_by_idx(int idx);

#endif // SSP_DRIVERS_GYRO_H