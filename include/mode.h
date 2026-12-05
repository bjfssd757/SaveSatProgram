#ifndef SSP_MODE_H
#define SSP_MODE_H

typedef enum {
    SSP_MODE_NORMAL,
    SSP_MODE_ATTENTION,
    SSP_MODE_ERROR,
    SSP_MODE_FATAL,
} ssp_mode;

ssp_mode ssp_mode_current(void);
void ssp_mode_set(ssp_mode mode);

#endif // SSP_MODE_H