#include "tasks/receiver.h"
#include "drivers/receiver.h"

static rtems_id s_rx_broadcast_queue_id;
static rtems_id s_task_id_self;

rtems_task Receiver_Task(rtems_task_argument argument) {
    ssp_task_rx_arg *arg = (ssp_task_rx_arg*)argument;
    rtems_interval dt = arg->dt;

    while (1) {
        char buf[SSP_TASK_RX_MAX_BUFFER_SIZE];
        int read_count = ssp_drv_rx_read(buf, SSP_TASK_RX_MAX_BUFFER_SIZE);
        if (read_count > 0) {
            rtems_message_queue_broadcast(
                s_rx_broadcast_queue_id,
                (const void*)buf,
                read_count,
                NULL
            );
        }

        rtems_task_wake_after(dt);
    }
}

rtems_status_code ssp_task_rx_init(ssp_task_rx_arg *argument) {
    rtems_status_code status = rtems_message_queue_create(
        rtems_build_name('R', 'X', 'B', 'C'),
        1,
        sizeof(char) * SSP_TASK_RX_MAX_MSG_SIZE,
        RTEMS_FIFO,
        &s_rx_broadcast_queue_id
    );

    if (status != RTEMS_SUCCESSFUL) return status;

    status = rtems_task_create(
        rtems_build_name('R', 'X', 'T', 'K'),
        5,
        4096,
        RTEMS_PREEMPT | RTEMS_NO_TIMESLICE | RTEMS_ASR | RTEMS_INTERRUPT_LEVEL(0),
        RTEMS_LOCAL,
        &s_task_id_self
    );

    if (status != RTEMS_SUCCESSFUL) return status;

    status = rtems_task_start(
        s_task_id_self,
        Receiver_Task,
        (rtems_task_argument)argument
    );

    return status;
}