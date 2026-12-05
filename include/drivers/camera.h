#ifndef SSP_DRIVERS_CAMERA_H
#define SSP_DRIVERS_CAMERA_H

#include "stream.h"

// function should take photo and write data to `wstream` param
void ssp_drv_cam_take_photo(ssp_stream *wstream);
void ssp_drv_cam_enable(void);
void ssp_drv_cam_disable(void);

#endif // SSP_DRIVERS_CAMERA_H