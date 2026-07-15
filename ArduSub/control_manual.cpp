/// -*- tab-width: 4; Mode: C++; c-basic-offset: 4; indent-tabs-mode: nil -*-
#include "Sub.h"

// manual_init - initialise manual controller
bool Sub::manual_init(bool ignore_checks)
{
    // Reuse the stabilize_init
    bool success =  stabilize_init(ignore_checks);
    gcs_send_text_fmt(MAV_SEVERITY_INFO, "MANUAL flight mode initialized!");
    return success;
}

// manual_run - runs the manual (passthrough) controller
// should be called at 100hz or more
void Sub::manual_run()
{
#if FRAME_CONFIG == TANKROV_FRAME
    // Tank-drive ROV: RC1=drive, RC2=turn, RC3=vertical. RC6 arming is handled
    // by Sub::tank_arm_check() (motors.cpp), not by the legacy yaw-stick path.
    if (!motors.armed() || !motors.get_interlock() || failsafe.radio) {
        motors.set_desired_spool_state(AP_Motors::DESIRED_SPIN_WHEN_ARMED);
        attitude_control.set_throttle_out_unstabilized(0, true, g.throttle_filt);
        motors.set_roll(0);
        motors.set_pitch(0);
        motors.set_yaw(0);
        motors.set_throttle(0);
        motors.set_forward(0);
        motors.set_lateral(0);
        return;
    }

    motors.set_desired_spool_state(AP_Motors::DESIRED_THROTTLE_UNLIMITED);

    float drive = channel_tank_drive->norm_input_dz();   // -1..+1, 0 in deadband
    float turn  = channel_tank_turn->norm_input_dz();
    float vert  = channel_vertical->norm_input_dz();

    // drive priority: RC1 outside deadband + TNK_DRV_BUF => pure fwd/rev, no pivot
    int16_t rc1_off = abs(channel_tank_drive->get_radio_in() - channel_tank_drive->get_radio_trim());
    if (rc1_off > channel_tank_drive->get_dead_zone() + g.tank_drive_buffer) {
        turn = 0;
    }

    // unused axes explicitly zeroed every cycle
    motors.set_roll(0);
    motors.set_pitch(0);
    motors.set_lateral(0);
    motors.set_forward(constrain_float(drive, -1, 1));
    motors.set_yaw(constrain_float(turn, -1, 1));
    motors.set_throttle(constrain_float(vert, -1, 1));   // MANUAL path uses raw bidirectional _throttle_in
#else
    // if not armed set throttle to zero and exit immediately
    if (!motors.armed() || !motors.get_interlock()) {
        motors.set_desired_spool_state(AP_Motors::DESIRED_SPIN_WHEN_ARMED);
        attitude_control.set_throttle_out_unstabilized(0,true,g.throttle_filt);
        return;
    }

    motors.set_desired_spool_state(AP_Motors::DESIRED_THROTTLE_UNLIMITED);

    motors.set_roll(channel_roll->norm_input());
    motors.set_pitch(channel_pitch->norm_input());
    motors.set_yaw(channel_yaw->norm_input());
    motors.set_throttle(channel_throttle->norm_input());
    motors.set_forward(channel_forward->norm_input());
    motors.set_lateral(channel_lateral->norm_input());
#endif
}