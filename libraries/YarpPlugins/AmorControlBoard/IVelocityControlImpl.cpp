// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "AmorControlBoard.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// ------------------ IVelocityControl related ----------------------------------------

yarp::dev::ReturnValue AmorControlBoard::velocityMove(int j, double sp)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_VECTOR7 velocities;

    if (std::lock_guard lock(handleMutex); amor_get_actual_velocities(handle, &velocities) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_velocities() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    velocities[j] = toRad(sp);

    std::lock_guard lock(handleMutex);
    return amor_set_velocities(handle, velocities) == AMOR_SUCCESS ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::velocityMove(const double * sp)
{
    AMOR_VECTOR7 velocities;

    for (int j = 0; j < AMOR_NUM_JOINTS; j++)
    {
        velocities[j] = toRad(sp[j]);
    }

    std::lock_guard lock(handleMutex);
    return amor_set_velocities(handle, velocities) == AMOR_SUCCESS ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// ----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::velocityMove(int n_joint, const int * joints, const double * spds)
{
    AMOR_VECTOR7 velocities;

    if (std::lock_guard lock(handleMutex); n_joint < AMOR_NUM_JOINTS && amor_get_actual_velocities(handle, &velocities) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_velocities() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int j = 0; j < n_joint; j++)
    {
        velocities[joints[j]] = toRad(spds[j]);
    }

    std::lock_guard lock(handleMutex);
    return amor_set_velocities(handle, velocities) == AMOR_SUCCESS ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTargetVelocity(int joint, double * vel)
{
    if (!indexWithinRange(joint))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_VECTOR7 velocities;

    if (std::lock_guard lock(handleMutex); amor_get_req_velocities(handle, &velocities) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_req_velocities() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    *vel = toDeg(velocities[joint]);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTargetVelocities(double * vels)
{
    AMOR_VECTOR7 velocities;

    if (std::lock_guard lock(handleMutex); amor_get_req_velocities(handle, &velocities) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_req_velocities() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int j = 0; j < AMOR_NUM_JOINTS; j++)
    {
        vels[j] = toDeg(velocities[j]);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTargetVelocities(int n_joint, const int * joints, double * vels)
{
    AMOR_VECTOR7 velocities;

    if (std::lock_guard lock(handleMutex); amor_get_req_velocities(handle, &velocities) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_req_velocities() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int j = 0; j < n_joint; j++)
    {
        vels[j] = toDeg(velocities[joints[j]]);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
