#ifndef SSP_DRIVERS_SENDER_H
#define SSP_DRIVERS_SENDER_H

#include "stream.h"

int ssp_drv_tx_write(const char* data, size_t size);
int ssp_drv_tx_write_stream(ssp_stream *stream, size_t size);
int ssp_drv_tx_write_stream_all(ssp_stream *stream);
void ssp_drv_tx_enable(void);
void ssp_drv_tx_disable(void);

#endif // SSP_DRIVERS_SENDER_H