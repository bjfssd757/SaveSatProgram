#ifndef ssp_TASKS_STABILITY_H
#define ssp_TASKS_STABILITY_H

#include <rtems.h>
#include <stdbool.h>
#include "utils.h"
#include "ladrc2.h"

typedef enum {
    SSP_STAB_MODE_IDLE = 0,
    SSP_STAB_MODE_STAB,
    SSP_STAB_MODE_SLEW
} ssp_stab_mode;

typedef struct {
    ssp_stab_mode  mode;
    ssp_vector3    inertia;
    float          dt;

    ssp_quaternion q_start;
    ssp_quaternion q_target;
    ssp_vector3    w_start;
    ssp_vector3    w_target;
    float          t_elapsed;
    float          t_duration;

    ssp_ladrc2     ctrl_x;
    ssp_ladrc2     ctrl_y;
    ssp_ladrc2     ctrl_z;
} ssp_stab_ctx;

typedef struct {
    ssp_stab_ctx *ctx;
    ssp_vector3 inertia;
    float omega_c, omega_o, dt;
} ssp_task_stab_queue_msg_init;

typedef struct {
    ssp_stab_ctx *ctx;
} ssp_task_stab_queue_msg_stab;

typedef struct {
    ssp_stab_ctx *ctx;
    ssp_quaternion q_target;
    ssp_vector3 w_target;
    float duration_sec;
} ssp_task_stab_queue_msg_slew;

typedef enum {
    SSP_TASK_STAB_QUEUE_MSG_TAG_INIT,
    SSP_TASK_STAB_QUEUE_MSG_TAG_STAB,
    SSP_TASK_STAB_QUEUE_MSG_TAG_SLEW,
} ssp_task_stab_queue_msg_tag;

typedef struct {
    ssp_task_stab_queue_msg_tag tag;
    union {
        ssp_task_stab_queue_msg_init init;
        ssp_task_stab_queue_msg_stab stab;
        ssp_task_stab_queue_msg_slew slew;
    };
} ssp_task_stab_queue_msg;

rtems_status_code ssp_task_stab_create_queue(rtems_id *id);
rtems_status_code ssp_stab_init(ssp_stab_ctx *ctx, ssp_vector3 inertia, float omega_c, float omega_o, float dt);
rtems_status_code ssp_stab_set_stab(ssp_stab_ctx *ctx);
rtems_status_code ssp_stab_set_slew(ssp_stab_ctx *ctx, ssp_quaternion q_target, ssp_vector3 w_target, float duration_sec);

#endif // ssp_TASKS_STABILITY_H