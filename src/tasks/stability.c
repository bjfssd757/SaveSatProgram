#include "tasks/stability.h"
#include <rtems.h>
#include "utils.h"
#include "ladrc2.h"
#include "drivers/wheel.h"
#include "drivers/gyro.h"
#include <math.h>
#include <rtems/rtems/status.h>
#include <stdlib.h>

static rtems_id s_task_id_self;

void ssp_stab_init_impl(ssp_stab_ctx *ctx, ssp_vector3 inertia, float omega_c, float omega_o, float dt);
void ssp_stab_set_stab_impl(ssp_stab_ctx *ctx);
void ssp_stab_set_slew_impl(ssp_stab_ctx *ctx, ssp_quaternion q_target, ssp_vector3 w_target, float duration_sec);
void ssp_stab_step(ssp_stab_ctx *ctx);

rtems_task Stability_Task(rtems_task_argument arg) {
    ssp_task_stab_queue_msg *msg = (ssp_task_stab_queue_msg*)arg;
    ssp_task_stab_queue_msg_init init = msg->init;

    ssp_stab_init_impl(init.ctx, init.inertia, init.omega_c, init.omega_o, init.dt);

    while (1) {
        ssp_stab_step(init.ctx);

        ssp_task_stab_queue_msg received_msg;
        size_t size;
        rtems_status_code status = rtems_message_queue_receive(
            s_task_id_self,
            &received_msg,
            &size,
            RTEMS_NO_WAIT,
            0
        );

        if (status == RTEMS_SUCCESSFUL) {
            switch (received_msg.tag) {
                case SSP_TASK_STAB_QUEUE_MSG_TAG_STAB:
                    ssp_stab_set_stab_impl(received_msg.stab.ctx);
                    break;
                case SSP_TASK_STAB_QUEUE_MSG_TAG_SLEW:
                    ssp_stab_set_slew_impl(
                        received_msg.slew.ctx,
                        received_msg.slew.q_target,
                        received_msg.slew.w_target,
                        received_msg.slew.duration_sec
                    );
                    break;
                default: break;
            }
        }

        rtems_task_wake_after(RTEMS_MILLISECONDS_TO_TICKS(100));
    }
}

rtems_status_code ssp_stab_init(ssp_stab_ctx *ctx, ssp_vector3 inertia, float omega_c, float omega_o, float dt) {
    ssp_task_stab_queue_msg *msg = malloc(sizeof(ssp_task_stab_queue_msg));
    if (!msg) return RTEMS_INTERNAL_ERROR;

    msg->tag = SSP_TASK_STAB_QUEUE_MSG_TAG_INIT;
    msg->init.ctx = ctx;
    msg->init.inertia = inertia;
    msg->init.omega_c = omega_c;
    msg->init.omega_o = omega_o;
    msg->init.dt = dt;

    rtems_status_code status = rtems_task_create(
        rtems_build_name('s', 't', 'b', 't'),
        20,
        8192,
        RTEMS_PREEMPT | RTEMS_NO_TIMESLICE | RTEMS_ASR | RTEMS_INTERRUPT_LEVEL(0),
        RTEMS_FLOATING_POINT | RTEMS_LOCAL,
        &s_task_id_self
    );

    if (status != RTEMS_SUCCESSFUL) return status;

    status = rtems_task_start(
        s_task_id_self,
        Stability_Task,
        (rtems_task_argument)msg
    );

    return status;
}

rtems_status_code ssp_stab_set_stab(ssp_stab_ctx *ctx) {
    ssp_task_stab_queue_msg *msg = malloc(sizeof(ssp_task_stab_queue_msg));
    if (!msg) return RTEMS_INTERNAL_ERROR;

    msg->tag = SSP_TASK_STAB_QUEUE_MSG_TAG_STAB;
    msg->stab.ctx = ctx;

    rtems_status_code status = rtems_message_queue_send(
        s_task_id_self,
        (const void*)msg,
        sizeof(ssp_task_stab_queue_msg)
    );
    return status;
}

rtems_status_code ssp_stab_set_slew(ssp_stab_ctx *ctx, ssp_quaternion q_target, ssp_vector3 w_target, float duration_sec) {
    ssp_task_stab_queue_msg *msg = malloc(sizeof(ssp_task_stab_queue_msg));
    if (!msg) return RTEMS_INTERNAL_ERROR;

    msg->tag = SSP_TASK_STAB_QUEUE_MSG_TAG_SLEW;
    msg->slew.ctx = ctx;
    msg->slew.q_target = q_target;
    msg->slew.w_target = w_target;
    msg->slew.duration_sec = duration_sec;

    rtems_status_code status = rtems_message_queue_send(
        s_task_id_self,
        (const void*)msg,
        sizeof(ssp_task_stab_queue_msg)
    );
    return status;
}

rtems_status_code ssp_task_stab_create_queue(rtems_id *id) {
    rtems_status_code status = rtems_message_queue_create(
        rtems_build_name('s', 't', 'b', 'q'),
        10,
        sizeof(ssp_task_stab_queue_msg),
        RTEMS_FIFO,
        &s_task_id_self
    );
    
    *id = s_task_id_self;
    return status;
}

static ssp_quaternion quat_conj(ssp_quaternion q) {
    ssp_quaternion r = { -q.x, -q.y, -q.z, q.w };
    return r;
}

static ssp_quaternion quat_mul(ssp_quaternion a, ssp_quaternion b) {
    ssp_quaternion r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}

static ssp_quaternion quat_normalize(ssp_quaternion q) {
    float norm = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (norm < 1e-6f) {
        ssp_quaternion id = { 0.0f, 0.0f, 0.0f, 1.0f };
        return id;
    }
    float inv = 1.0f / norm;
    ssp_quaternion r = { q.x * inv, q.y * inv, q.z * inv, q.w * inv };
    return r;
}

static ssp_vector3 quat_angle_error(ssp_quaternion q_ref, ssp_quaternion q_curr) {
    ssp_quaternion q_err = quat_mul(quat_conj(q_ref), q_curr);
    float sign = (q_err.w >= 0.0f) ? 1.0f : -1.0f;
    ssp_vector3 err = {
        2.0f * sign * q_err.x,
        2.0f * sign * q_err.y,
        2.0f * sign * q_err.z
    };
    return err;
}

static ssp_quaternion rotvec_to_quat(ssp_vector3 rot) {
    float angle = sqrtf(rot.x * rot.x + rot.y * rot.y + rot.z * rot.z);
    ssp_quaternion q = { 0.0f, 0.0f, 0.0f, 1.0f };
    if (angle > 1e-6f) {
        float half_a = 0.5f * angle;
        float k = sinf(half_a) / angle;
        q.x = rot.x * k;
        q.y = rot.y * k;
        q.z = rot.z * k;
        q.w = cosf(half_a);
    }
    return q;
}

void ssp_stab_init_impl(ssp_stab_ctx *ctx, ssp_vector3 inertia, float omega_c, float omega_o, float dt) {
    ctx->mode = SSP_STAB_MODE_IDLE;
    ctx->inertia = inertia;
    ctx->dt = dt;
    ctx->t_elapsed = 0.0f;
    ctx->t_duration = 0.0f;

    for (int i = 0; i < 3; i++) {
        ssp_drv_whl_enable(i);
        ssp_drv_gyro_enable(i);
    }

    float max_t = (float)ssp_drv_whl_max_torque();
    ssp_ladrc2_init(&ctx->ctrl_x, 1.0f / inertia.x, omega_c, omega_o, dt, -max_t, max_t);
    ssp_ladrc2_init(&ctx->ctrl_y, 1.0f / inertia.y, omega_c, omega_o, dt, -max_t, max_t);
    ssp_ladrc2_init(&ctx->ctrl_z, 1.0f / inertia.z, omega_c, omega_o, dt, -max_t, max_t);
}

void ssp_stab_set_stab_impl(ssp_stab_ctx *ctx) {
    ctx->q_target = quat_normalize(ssp_drv_gyro_read());
    ctx->w_target.x = 0.0f;
    ctx->w_target.y = 0.0f;
    ctx->w_target.z = 0.0f;

    ssp_ladrc2_reset(&ctx->ctrl_x, 0.0f);
    ssp_ladrc2_reset(&ctx->ctrl_y, 0.0f);
    ssp_ladrc2_reset(&ctx->ctrl_z, 0.0f);

    ctx->mode = SSP_STAB_MODE_STAB;
}

void ssp_stab_set_slew_impl(ssp_stab_ctx *ctx, ssp_quaternion q_target, ssp_vector3 w_target, float duration_sec) {
    ctx->q_start = quat_normalize(ssp_drv_gyro_read());
    ctx->q_target = quat_normalize(q_target);

    float dot = ctx->q_start.x * ctx->q_target.x +
                ctx->q_start.y * ctx->q_target.y +
                ctx->q_start.z * ctx->q_target.z +
                ctx->q_start.w * ctx->q_target.w;
    if (dot < 0.0f) {
        ctx->q_target.x = -ctx->q_target.x;
        ctx->q_target.y = -ctx->q_target.y;
        ctx->q_target.z = -ctx->q_target.z;
        ctx->q_target.w = -ctx->q_target.w;
    }

    ctx->w_start.x = ctx->ctrl_x.z2;
    ctx->w_start.y = ctx->ctrl_y.z2;
    ctx->w_start.z = ctx->ctrl_z.z2;

    ctx->w_target = w_target;
    ctx->t_elapsed = 0.0f;
    ctx->t_duration = (duration_sec > 0.01f) ? duration_sec : 0.01f;
    ctx->mode = SSP_STAB_MODE_SLEW;
}

void ssp_stab_step(ssp_stab_ctx *ctx) {
    if (ctx->mode == SSP_STAB_MODE_IDLE) {
        ssp_vector3 zero = { 0.0f, 0.0f, 0.0f };
        ssp_drv_whl_set_torque(zero);
        return;
    }

    ssp_quaternion q_curr = quat_normalize(ssp_drv_gyro_read());
    ssp_quaternion q_ref = ctx->q_target;
    ssp_vector3 w_ref = { 0.0f, 0.0f, 0.0f };
    ssp_vector3 dw_ref = { 0.0f, 0.0f, 0.0f };

    if (ctx->mode == SSP_STAB_MODE_SLEW) {
        if (ctx->t_elapsed < ctx->t_duration) {
            float T = ctx->t_duration;
            float s = ctx->t_elapsed / T;
            float s2 = s * s;
            float s3 = s2 * s;

            float h10 = s3 - 2.0f * s2 + s;
            float h01 = -2.0f * s3 + 3.0f * s2;
            float h11 = s3 - s2;

            float dh10 = 3.0f * s2 - 4.0f * s + 1.0f;
            float dh01 = (-6.0f * s2 + 6.0f * s) / T;
            float dh11 = 3.0f * s2 - 2.0f * s;

            float d2h10 = (6.0f * s - 4.0f) / T;
            float d2h01 = (-12.0f * s + 6.0f) / (T * T);
            float d2h11 = (6.0f * s - 2.0f) / T;

            ssp_vector3 total_rot = quat_angle_error(ctx->q_start, ctx->q_target);
            ssp_vector3 theta_ref;

            theta_ref.x = h01 * total_rot.x + h10 * (ctx->w_start.x * T) + h11 * (ctx->w_target.x * T);
            theta_ref.y = h01 * total_rot.y + h10 * (ctx->w_start.y * T) + h11 * (ctx->w_target.y * T);
            theta_ref.z = h01 * total_rot.z + h10 * (ctx->w_start.z * T) + h11 * (ctx->w_target.z * T);

            w_ref.x = dh01 * total_rot.x + dh10 * ctx->w_start.x + dh11 * ctx->w_target.x;
            w_ref.y = dh01 * total_rot.y + dh10 * ctx->w_start.y + dh11 * ctx->w_target.y;
            w_ref.z = dh01 * total_rot.z + dh10 * ctx->w_start.z + dh11 * ctx->w_target.z;

            dw_ref.x = d2h01 * total_rot.x + d2h10 * ctx->w_start.x + d2h11 * ctx->w_target.x;
            dw_ref.y = d2h01 * total_rot.y + d2h10 * ctx->w_start.y + d2h11 * ctx->w_target.y;
            dw_ref.z = d2h01 * total_rot.z + d2h10 * ctx->w_start.z + d2h11 * ctx->w_target.z;

            q_ref = quat_normalize(quat_mul(ctx->q_start, rotvec_to_quat(theta_ref)));
            ctx->t_elapsed += ctx->dt;
        } else {
            float dt_over = ctx->t_elapsed - ctx->t_duration;
            ctx->t_elapsed += ctx->dt;

            ssp_vector3 rot_over = {
                ctx->w_target.x * dt_over,
                ctx->w_target.y * dt_over,
                ctx->w_target.z * dt_over
            };
            q_ref = quat_normalize(quat_mul(ctx->q_target, rotvec_to_quat(rot_over)));
            w_ref = ctx->w_target;
        }
    }

    ssp_vector3 err_angle = quat_angle_error(q_ref, q_curr);

    ssp_vector3 body_torque;
    body_torque.x = ssp_ladrc2_update_ff(&ctx->ctrl_x, 0.0f, w_ref.x, dw_ref.x, err_angle.x);
    body_torque.y = ssp_ladrc2_update_ff(&ctx->ctrl_y, 0.0f, w_ref.y, dw_ref.y, err_angle.y);
    body_torque.z = ssp_ladrc2_update_ff(&ctx->ctrl_z, 0.0f, w_ref.z, dw_ref.z, err_angle.z);

    ssp_vector3 wheel_torque = {
        -body_torque.x,
        -body_torque.y,
        -body_torque.z
    };
    ssp_drv_whl_set_torque(wheel_torque);
}