#include "amr_state.h"
#include "amr_config.h"

AmrState g_amr = {

    // Left wheel
    {
        PCNT_UNIT_0,
        ENC_L_A,
        ENC_L_B,
        INVERT_L,
        0,
        0.0f,
        0.0f
    },

    // Right wheel
    {
        PCNT_UNIT_1,
        ENC_R_A,
        ENC_R_B,
        INVERT_R,
        0,
        0.0f,
        0.0f
    },

    // Control parameters
    {
        DEFAULT_VMAX_CMS,
        DEFAULT_PWM_MIN,

        DEFAULT_ACCEL,
        DEFAULT_DECEL,

        DEFAULT_V_CREEP,
        DEFAULT_TOL_CM,

        DEFAULT_KP_V,
        DEFAULT_KI_V,

        DEFAULT_KSYNC,

        DEFAULT_B_CM,
        DEFAULT_TOL_DEG,
        DEFAULT_KW
    },

    MotionMode::IDLE,

    0.0f,
    30.0f,
    0.0f,

    0,
    0,

    0,

    0.0f,
    0.0f,
    0.0f,
    0.0f,
    0.0f,

    0.0f,
    0.0f,

    0.0f,
    0.0f,

    false,

    0,

    0.0f,
    0.0f,
    0,

    0,
    0
};
