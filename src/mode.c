#include "mode.h"

static int s_current_mode = SSP_MODE_NORMAL;

ssp_mode ssp_mode_current(void) {
    return (ssp_mode)__atomic_load_n(&s_current_mode, __ATOMIC_SEQ_CST);
}

void ssp_mode_set(ssp_mode mode) {
    __atomic_store_n(&s_current_mode, (int)mode, __ATOMIC_SEQ_CST);
}
