// -*- tab-width: 4; Mode: C++; c-basic-offset: 4; indent-tabs-mode: nil -*-

/// @file	AP_MotorsTankROV.h
/// @brief	Motor control class for tank-drive ROV (5 thrusters: 2 horizontal tank drive + 3 vertical)

#ifndef __AP_MOTORS_TANKROV_H__
#define __AP_MOTORS_TANKROV_H__

#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>        // ArduPilot Mega Vector/Matrix math Library
#include <RC_Channel/RC_Channel.h>     // RC Channel Library
#include "AP_Motors6DOF.h"    // Parent Motors Matrix library

/// @class      AP_MotorsTankROV
class AP_MotorsTankROV : public AP_Motors6DOF {
public:

    /// Constructor
    AP_MotorsTankROV(uint16_t loop_rate, uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT) :
        AP_Motors6DOF(loop_rate, speed_hz)
    { };

    // setup_motors - configures the motors for the Tank ROV
    virtual void        setup_motors();

protected:

};

#endif  // AP_MotorsTankROV
