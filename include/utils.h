#ifndef SSP_UTILS_H
#define SSP_UTILS_H

typedef struct {
    float x, y, z;
} ssp_vector3;

typedef struct {
    float x, y, z, w;
} ssp_quaternion;

typedef enum {
    SSP_AXIS_X, SSP_AXIS_Y, SSP_AXIS_Z, SSP_AXIS_W
} ssp_axis;

#endif // SSP_UTILS_H