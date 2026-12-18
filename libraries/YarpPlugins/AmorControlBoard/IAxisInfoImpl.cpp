// -*- mode:C++; tab-width:4; c-basic-offset:4; indent-tabs-mode:nil -*-

#include "AmorControlBoard.hpp"

#include <yarp/os/LogStream.h>

#include "LogComponent.hpp"

using namespace roboticslab;

// ------------------- IAxisInfo related ------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getAxisName(int axis, std::string & name)
{
    if (!indexWithinRange(axis))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    switch (axis)
    {
        case 0:
            name = "A1";
            break;
        case 1:
            name = "A2";
            break;
        case 2:
            name = "A2.5";
            break;
        case 3:
            name = "A3";
            break;
        case 4:
            name = "A4";
            break;
        case 5:
            name = "A5";
            break;
        case 6:
            name = "A6";
            break;
        default:
            yCError(ACB) << "Unrecognized axis:" << axis;
            return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------

yarp::dev::ReturnValue AmorControlBoard::getJointType(int axis, yarp::dev::JointTypeEnum & type)
{
    if (!indexWithinRange(axis))
    {
        return yarp::dev::ReturnValue_error_input_out_of_bounds;
    }

    type = yarp::dev::JointTypeEnum::VOCAB_JOINTTYPE_REVOLUTE;

    return yarp::dev::ReturnValue_ok;
}

// -----------------------------------------------------------------------------
