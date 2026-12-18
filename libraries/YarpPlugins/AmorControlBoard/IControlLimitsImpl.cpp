// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "AmorControlBoard.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// ------------------- IControlLimits related ------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setPosLimits(int axis, double min, double max)
{
    yCError(ACB) << "setLimits() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getPosLimits(int axis, double * min, double * max)
{
    if (!indexWithinRange(axis))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_JOINT_INFO parameters;

    if (std::lock_guard lock(handleMutex); amor_get_joint_info(handle, axis, &parameters) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_joint_info() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    if (parameters.lowerJointLimit == 0.0 && parameters.upperJointLimit == 0.0)
    {
        *min = -180.0;
        *max = 180.0;
    }
    else
    {
        *min = toDeg(parameters.lowerJointLimit);
        *max = toDeg(parameters.upperJointLimit);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setVelLimits(int axis, double min, double max)
{
    yCError(ACB) << "setVelLimits() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getVelLimits(int axis, double * min, double * max)
{
    if (!indexWithinRange(axis))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_JOINT_INFO parameters;

    if (std::lock_guard lock(handleMutex); amor_get_joint_info(handle, axis, &parameters) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_joint_info() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    *max = toDeg(parameters.maxVelocity);
    *min = -(*max);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
