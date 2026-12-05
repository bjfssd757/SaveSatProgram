#ifndef SSP_DRIVERS_RECEIVER_H
#define SSP_DRIVERS_RECEIVER_H

#include "stream.h"

int ssp_drv_rx_read(char* buf, size_t size);
int ssp_drv_rx_read_stream(ssp_stream *stream, size_t size);
int ssp_drv_rx_read_stream_all(ssp_stream *stream);
void ssp_drv_rx_enable(void);
void ssp_drv_rx_disable(void);

#endif // SSP_DRIVERS_RECEIVER_H