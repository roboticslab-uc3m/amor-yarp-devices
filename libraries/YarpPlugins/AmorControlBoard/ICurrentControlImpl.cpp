// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "AmorControlBoard.hpp"

#include <algorithm>

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// ------------------ ICurrentControl Related -----------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getNumberOfMotors(int * ax)
{
    std::size_t axes;
    auto ret = getAxes(axes);
    *ax = static_cast<int>(axes);
    return ret;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getCurrent(int m, double * curr)
{
    if (!indexWithinRange(m))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_VECTOR7 currents;

    if (std::lock_guard lock(handleMutex); amor_get_actual_currents(handle, &currents) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_currents() failed:", amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    *curr = currents[m];

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getCurrents(double * currs)
{
    AMOR_VECTOR7 currents;

    if (std::lock_guard lock(handleMutex); amor_get_actual_currents(handle, &currents) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_currents() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    std::copy(currents, currents + AMOR_NUM_JOINTS, currs);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getCurrentRange(int m, double * min, double * max)
{
    if (!indexWithinRange(m))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_JOINT_INFO parameters;

    if (std::lock_guard lock(handleMutex); amor_get_joint_info(handle, m, &parameters) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_joint_info() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    *min = -parameters.maxCurrent;
    *max = parameters.maxCurrent;

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getCurrentRanges(double * min, double * max)
{
    bool ok = true;

    for (int j = 0; j < AMOR_NUM_JOINTS; j++)
    {
        ok &= getCurrentRange(j, &min[j], &max[j]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setRefCurrent(int m, double curr)
{
    if (!indexWithinRange(m))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_VECTOR7 currents;

    if (std::lock_guard lock(handleMutex); amor_get_actual_currents(handle, &currents) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_currents() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    currents[m] = curr;

    if (std::lock_guard lock(handleMutex); amor_set_currents(handle, currents) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_set_currents() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setRefCurrents(const double * currs)
{
    AMOR_VECTOR7 currents;

    std::copy(currs, currs + AMOR_NUM_JOINTS, currents);

    if (std::lock_guard lock(handleMutex); amor_set_currents(handle, currents) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_set_currents() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setRefCurrents(int n_motor, const int * motors, const double * currs)
{
    AMOR_VECTOR7 currents;

    if (std::lock_guard lock(handleMutex); amor_get_actual_currents(handle, &currents) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_actual_currents() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    for (int i = 0; i < n_motor; i++)
    {
        currents[motors[i]] = currs[i];
    }

    if (std::lock_guard lock(handleMutex); amor_set_currents(handle, currents) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_set_currents() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getRefCurrent(int m, double *curr)
{
    if (!indexWithinRange(m))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    AMOR_VECTOR7 currents;

    if (std::lock_guard lock(handleMutex); amor_get_req_currents(handle, &currents) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_req_currents() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    *curr = currents[m];

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getRefCurrents(double * currs)
{
    AMOR_VECTOR7 currents;

    if (std::lock_guard lock(handleMutex); amor_get_req_currents(handle, &currents) != AMOR_SUCCESS)
    {
        yCError(ACB) << "amor_get_req_currents() failed:" << amor_error();
        return yarp::dev::ReturnValue_error_method_failed;
    }

    std::copy(currents, currents + AMOR_NUM_JOINTS, currs);

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
