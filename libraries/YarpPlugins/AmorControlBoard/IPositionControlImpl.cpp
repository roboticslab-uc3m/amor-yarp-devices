// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "AmorControlBoard.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// ------------------- IPositionControl related --------------------------------

yarp::dev::ReturnValue AmorControlBoard::getAxes(std::size_t & ax)
{
    ax = AMOR_NUM_JOINTS;
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::positionMove(int j, double ref)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_VECTOR7 positions;

    if (std::lock_guard lock(handleMutex); amor_get_actual_positions(handle, &positions) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_positions(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    positions[j] = toRad(ref);

    std::lock_guard lock(handleMutex);
    return amor_set_positions(handle, positions) == AMOR_SUCCESS ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::positionMove(const double * refs)
{
    AMOR_VECTOR7 positions;

    for (int j = 0; j < AMOR_NUM_JOINTS; j++)
    {
        positions[j] = toRad(refs[j]);
    }

    std::lock_guard lock(handleMutex);
    return amor_set_positions(handle, positions) == AMOR_SUCCESS ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::positionMove(int n_joint, const int * joints, const double * refs)
{
    AMOR_VECTOR7 positions;

    if (std::lock_guard lock(handleMutex); n_joint < AMOR_NUM_JOINTS && amor_get_actual_positions(handle, &positions) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_positions(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int j = 0; j < n_joint; j++)
    {
        positions[joints[j]] = toRad(refs[j]);
    }

    std::lock_guard lock(handleMutex);
    return amor_set_positions(handle, positions) == AMOR_SUCCESS ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::relativeMove(int j, double delta)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_VECTOR7 positions;

    if (std::lock_guard lock(handleMutex); amor_get_actual_positions(handle, &positions) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_positions(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    positions[j] += toRad(delta);

    std::lock_guard lock(handleMutex);
    return amor_set_positions(handle, positions) == AMOR_SUCCESS ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::relativeMove(const double * deltas)
{
    AMOR_VECTOR7 positions;

    for (int j = 0; j < AMOR_NUM_JOINTS; j++)
    {
        positions[j] += toRad(deltas[j]);
    }

    std::lock_guard lock(handleMutex);
    return amor_set_positions(handle, positions) == AMOR_SUCCESS ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::relativeMove(int n_joint, const int * joints, const double * deltas)
{
    AMOR_VECTOR7 positions;

    if (std::lock_guard lock(handleMutex); n_joint < AMOR_NUM_JOINTS && amor_get_actual_positions(handle, &positions) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_positions(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int j = 0; j < n_joint; j++)
    {
        positions[joints[j]] += toRad(deltas[j]);
    }

    std::lock_guard lock(handleMutex);
    return amor_set_positions(handle, positions) == AMOR_SUCCESS ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::checkMotionDone(int j, bool & flag)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    return checkMotionDone(flag);
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::checkMotionDone(bool & flag)
{
    amor_movement_status status;

    if (std::lock_guard lock(handleMutex); amor_get_movement_status(handle, &status) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_movement_status(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    flag = (status == AMOR_MOVEMENT_STATUS_FINISHED);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::checkMotionDone(const std::vector<int> & joints, bool & flag)
{
    amor_movement_status status;

    if (std::lock_guard lock(handleMutex); amor_get_movement_status(handle, &status) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_movement_status(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    flag = (status == AMOR_MOVEMENT_STATUS_FINISHED);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setTrajSpeed(int j, double sp)
{
    yCError(ACB) << "setTrajSpeed() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setTrajSpeeds(const double * spds)
{
    yCError(ACB) << "setTrajSpeeds() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setTrajSpeeds(int n_joint, const int * joints, const double * spds)
{
    yCError(ACB) << "setTrajSpeeds() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setTrajAcceleration(int j, double acc)
{
    yCError(ACB) << "setTrajAcceleration() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setTrajAccelerations(const double * accs)
{
    yCError(ACB) << "setTrajAccelerations() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setTrajAccelerations(int n_joint, const int * joints, const double * accs)
{
    yCError(ACB) << "setTrajAccelerations() not available";
    return yarp::dev::ReturnValue_error_not_implemented_by_device;
}


// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTrajSpeed(int j, double *ref)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_JOINT_INFO parameters;

    if (std::lock_guard lock(handleMutex); amor_get_joint_info(handle, j, &parameters) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_joint_info(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    *ref = toDeg(parameters.maxVelocity);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTrajSpeeds(double * spds)
{
    for (int j = 0; j < AMOR_NUM_JOINTS; j++)
    {
        AMOR_JOINT_INFO parameters;

        if (std::lock_guard lock(handleMutex); amor_get_joint_info(handle, j, &parameters) != AMOR_SUCCESS)
        {
            yCError(ACB) << "amor_get_joint_info(): " << amor_error();
            return yarp::dev::ReturnValue_error_method_failed;
        }

        spds[j] = toDeg(parameters.maxVelocity);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTrajSpeeds(int n_joint, const int * joints, double * spds)
{
    for (int j = 0; j < n_joint; j++)
    {
        AMOR_JOINT_INFO parameters;

        if (std::lock_guard lock(handleMutex); amor_get_joint_info(handle, joints[j], &parameters) != AMOR_SUCCESS)
        {
            yCError(ACB) << "amor_get_joint_info(): " << amor_error();
            return yarp::dev::ReturnValue_error_method_failed;
        }

        spds[j] = toDeg(parameters.maxVelocity);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTrajAcceleration(int j, double * acc)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_JOINT_INFO parameters;

    if (std::lock_guard lock(handleMutex); amor_get_joint_info(handle, j, &parameters) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_joint_info(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    *acc = toDeg(parameters.maxAcceleration);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTrajAccelerations(double * accs)
{
    for (int j = 0; j < AMOR_NUM_JOINTS; j++)
    {
        AMOR_JOINT_INFO parameters;

        if (std::lock_guard lock(handleMutex); amor_get_joint_info(handle, j, &parameters) != AMOR_SUCCESS)
        {
            yCError(ACB) << "amor_get_joint_info(): " << amor_error();
            return yarp::dev::ReturnValue_error_method_failed;
        }

        accs[j] = toDeg(parameters.maxAcceleration);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTrajAccelerations(int n_joint, const int * joints, double * accs)
{
    for (int j = 0; j < n_joint; j++)
    {
        AMOR_JOINT_INFO parameters;

        if (std::lock_guard lock(handleMutex); amor_get_joint_info(handle, joints[j], &parameters) != AMOR_SUCCESS)
        {
            yCError(ACB) << "amor_get_joint_info(): " << amor_error();
            return yarp::dev::ReturnValue_error_method_failed;
        }

        accs[j] = toDeg(parameters.maxAcceleration);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::stop(int j)
{
    yCWarning(ACB, "Selective stop not available, stopping all joints at once (%d)", j);

    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    return stop();
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::stop()
{
    std::lock_guard lock(handleMutex);
    return amor_controlled_stop(handle) == AMOR_SUCCESS ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::stop(int n_joint, const int * joints)
{
    yCWarning(ACB, "Selective stop not available, stopping all joints at once (%d)", n_joint);
    return stop();
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTargetPosition(int joint, double * ref)
{
    if (!indexWithinRange(joint))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_VECTOR7 positions;

    if (std::lock_guard lock(handleMutex); amor_get_req_positions(handle, &positions) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_req_positions(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    *ref = toDeg(positions[joint]);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTargetPositions(double * refs)
{
    AMOR_VECTOR7 positions;

    if (std::lock_guard lock(handleMutex); amor_get_req_positions(handle, &positions) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_req_positions(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int j = 0; j < AMOR_NUM_JOINTS; j++)
    {
        refs[j] = toDeg(positions[j]);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getTargetPositions(int n_joint, const int * joints, double * refs)
{
    AMOR_VECTOR7 positions;

    if (std::lock_guard lock(handleMutex); amor_get_req_positions(handle, &positions) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_req_positions(): " << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int j = 0; j < n_joint; j++)
    {
        refs[j] = toDeg(positions[joints[j]]);
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
