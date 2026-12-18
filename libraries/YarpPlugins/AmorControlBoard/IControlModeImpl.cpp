// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "AmorControlBoard.hpp"

using namespace roboticslab;

// ------------------- IControlMode related ------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getAvailableControlModes(int j, std::vector<yarp::dev::SelectableControlModeEnum> & avail)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    avail = {yarp::dev::SelectableControlModeEnum::VOCAB_CM_POSITION};
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getControlMode(int j, yarp::dev::ControlModeEnum & mode)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    mode = static_cast<yarp::dev::ControlModeEnum>(controlMode);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getControlModes(std::vector<yarp::dev::ControlModeEnum> & modes)
{
    bool ok = true;

    modes.resize(AMOR_NUM_JOINTS);

    for (unsigned int i = 0; i < AMOR_NUM_JOINTS; i++)
    {
        ok &= getControlMode(i, modes[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getControlModes(const std::vector<int> & joints, std::vector<yarp::dev::ControlModeEnum> & modes)
{
    bool ok = true;

    modes.resize(joints.size());

    for (unsigned int i = 0; i < joints.size(); i++)
    {
        ok &= getControlMode(joints[i], modes[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setControlMode(int j, yarp::dev::SelectableControlModeEnum mode)
{
    if (!indexWithinRange(j))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    controlMode = static_cast<yarp::conf::vocab32_t>(mode);
    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setControlModes(const std::vector<int> & joints, const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    bool ok = true;

    for (unsigned int i = 0; i < joints.size(); i++)
    {
        ok &= setControlMode(joints[i], modes[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::setControlModes(const std::vector<yarp::dev::SelectableControlModeEnum> & modes)
{
    bool ok = true;

    for (unsigned int i = 0; i < AMOR_NUM_JOINTS; i++)
    {
        ok &= setControlMode(i, modes[i]);
    }

    return ok ? yarp::dev::ReturnValue_ok : yarp::dev::ReturnValue_error_method_failed;
}

// -----------------------------------------------------------------------------
