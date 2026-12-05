#include <cfg.h>
#include <rtems.h>
#include <rtems/rtems/modes.h>
#include <stdio.h>
#include <stdlib.h>
#include "drivers/camera.h"
#include "drivers/gyro.h"
#include "drivers/receiver.h"
#include "drivers/sender.h"
#include "drivers/wheel.h"
#include "utils.h"
#include "tasks/stability.h"

rtems_task Init(rtems_task_argument args)
{
    ssp_drv_cam_enable();

    ssp_drv_gyro_enable(ssp_drv_gyro_get_idx_by_axis(SSP_AXIS_X));
    ssp_drv_gyro_enable(ssp_drv_gyro_get_idx_by_axis(SSP_AXIS_Y));
    ssp_drv_gyro_enable(ssp_drv_gyro_get_idx_by_axis(SSP_AXIS_Z));

    ssp_drv_whl_enable(ssp_drv_whl_get_idx_by_axis(SSP_AXIS_X));
    ssp_drv_whl_enable(ssp_drv_whl_get_idx_by_axis(SSP_AXIS_Y));
    ssp_drv_whl_enable(ssp_drv_whl_get_idx_by_axis(SSP_AXIS_Z));

    ssp_drv_rx_enable();
    
    // ===== Init and start stablity task =====
    {
        ssp_stab_ctx ctx;
        ssp_vector3 inertia = { 2.5f, 2.5f, 1.8f };
        float dt = 0.01f; // 100 Hz
        float omega_c = 1.0f;
        float omega_o = 4.0f * omega_c;

        ssp_stab_init(&ctx, inertia, omega_c, omega_o, dt);
        ssp_stab_set_stab(&ctx);
    }
    // ========================================


    printf("Hello from ERC32!\n\n");

    exit(0);
}

