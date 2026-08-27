#include "AP_RCProtocol_config.h"

#if AP_RCPROTOCOL_FDM_ENABLED

#include "AP_RCProtocol_FDM.h"

#include <AP_HAL/AP_HAL.h>
#include <SITL/SITL.h>

extern const AP_HAL::HAL& hal;

void AP_RCProtocol_FDM::update()
{
    const auto sitl = AP::sitl();
    if (sitl == nullptr) {
        return;
    }

    const auto &fdm = sitl->state;

    // see if there's fresh input.  Until timestamps are worked out,
    // just check for non-zero values:
    if (fdm.rcin_chan_count == 0) {
        return;
    }

    // simulate RC input at 50Hz
    if (AP_HAL::millis() - last_input_ms < 20) {
        return;
    }

    // scale from FDM 0-1 floats to PWM values
    // these are the values that will be fed into the autopilot.
    uint16_t pwm_input[16];
    const uint8_t count = MIN(ARRAY_SIZE(pwm_input), fdm.rcin_chan_count);
    for (uint8_t i=0; i<count; i++) {
        pwm_input[i] = 1000 + fdm.rcin[i] * 1000;
    }

    // simulate the SIM_RC_FAIL receiver failure modes.
    // AP_RCProtocol_UDP is the reference implementation for these; the
    // semantics are deliberately duplicated here so that SIM_RC_FAIL
    // behaves the same however the RC input reaches the autopilot.
    // no default case; the compiler will complain if a mode is added.
    bool failsafe = false;
    switch (sitl->rc_fail) {
    case SITL::SIM::SITL_RCFail_None:
        break;
    case SITL::SIM::SITL_RCFail_NoPulses:
        // no input at all; do not update last_input_ms
        return;
    case SITL::SIM::SITL_RCFail_Throttle950:
        // discard anything the FDM just supplied and set values to
        // bind values.  An FDM supplying fewer than 3 channels has no
        // throttle channel to reset.
        for (uint8_t i=0; i<count; i++) {
            pwm_input[i] = 1500;  // centre all inputs
        }
        if (count > 2) {
            pwm_input[2] = 950;  // reset throttle (assumed to be on channel 3...)
        }
        break;
    case SITL::SIM::SITL_RCFail_Protocol_Fail_Bit_Set:
        for (uint8_t i=0; i<count; i++) {
            pwm_input[i] = 1456;  // flag value for inputs
        }
        failsafe = true;
        break;
    }

    last_input_ms = AP_HAL::millis();

    add_input(
        count,
        pwm_input,
        failsafe,
        0, // check me
        0  // link quality
        );
}

#endif // AP_RCPROTOCOL_FDM_ENABLED
