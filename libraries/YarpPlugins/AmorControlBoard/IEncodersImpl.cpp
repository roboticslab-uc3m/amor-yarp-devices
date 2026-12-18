// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "AmorControlBoard.hpp"

#include <algorithm> // std::fill_n

#include <yarp/os/LogStream.h>
#include <yarp/os/Time.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// ------------------ IEncoders related -----------------------------------------

yarp::dev::ReturnValue AmorControlBoard::resetEncoder(int j)
{
    yCError(ACB) << "resetEncoder() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::resetEncoders()
{
    yCError(ACB) << "resetEncoders() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setEncoder(int j, double val)
{
    yCError(ACB) << "setEncoder() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setEncoders(const double * vals)
{
    yCError(ACB) << "setEncoders() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getEncoder(int j, double * v)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_VECTOR7 positions;

    if (std::lock_guard lock(handleMutex); amor_get_actual_positions(handle, &positions) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_positions() failed: " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    *v = toDeg(positions[j]);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getEncoders(double * encs)
{
    AMOR_VECTOR7 positions;

    if (std::lock_guard lock(handleMutex); amor_get_actual_positions(handle, &positions) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_positions() failed: " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int j = 0; j < AMOR_NUM_JOINTS; j++)
    {
        encs[j] = toDeg(positions[j]);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getEncoderSpeed(int j, double * sp)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_VECTOR7 velocities;

    if (std::lock_guard lock(handleMutex); amor_get_actual_velocities(handle, &velocities) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_velocities() failed: " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    *sp = toDeg(velocities[j]);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getEncoderSpeeds(double * spds)
{
    AMOR_VECTOR7 velocities;

    if (std::lock_guard lock(handleMutex); amor_get_actual_velocities(handle, &velocities) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_velocities() failed: " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int j = 0; j < AMOR_NUM_JOINTS; j++)
    {
        spds[j] = toDeg(velocities[j]);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getEncoderAcceleration(int j, double * spds)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getEncoderAccelerations(double * accs)
{
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// ------------------ IEncodersTimed related -----------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getEncodersTimed(double * encs, double * time)
{
    double now = yarp::os::Time::now();
    std::fill_n(time, AMOR_NUM_JOINTS, now);
    return getEncoders(encs);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getEncoderTimed(int j, double * encs, double * time)
{
    *time = yarp::os::Time::now();
    return getEncoder(j, encs);
}

// -----------------------------------------------------------------------------
