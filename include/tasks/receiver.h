#ifndef SSP_TASKS_RECEIVER_H
#define SSP_TASKS_RECEIVER_H

#include <rtems.h>

#define SSP_TASK_RX_MAX_MSG_SIZE 256
#define SSP_TASK_RX_MAX_BUFFER_SIZE 64

typedef struct {
    rtems_interval dt
} ssp_task_rx_arg;

rtems_status_code ssp_task_rx_init(ssp_task_rx_arg *argument);

#endif // SSP_TASKS_RECEIVER_H