
/// @file CImuMonitor.cpp
/// @brief Implementation of the IMU monitor class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CImuMonitor.h"
#include "Eigen/Dense"

static_assert(std::is_same_v<NImuMonitorApi::CRedundantInputDataBahrsV2, CImuMonitorBahrsV2::RedundantInputData>, "Error: CImuMonitorBahrsV2 mismatch of input type declarations.");
static_assert(std::is_same_v<NImuMonitorApi::COutputData, CImuMonitorBahrsV2::OutputData>, "Error: CImuMonitorBahrsV2 mismatch of output type declarations.");

static_assert(std::is_same_v<NImuMonitorApi::CRedundantInputDataBahrsV3, CImuMonitorBahrsV3::RedundantInputData>, "Error: CImuMonitorBahrsV3 mismatch of input type declarations.");
static_assert(std::is_same_v<NImuMonitorApi::COutputData, CImuMonitorBahrsV3::OutputData>, "Error: CImuMonitorBahrsV3 mismatch of output type declarations.");

