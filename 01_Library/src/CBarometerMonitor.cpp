/// @file CBarometerMonitor.cpp
/// @brief Implementation of the Barometer monitor class.
/// @copyright Copyright 2024. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CBarometerMonitor.h"

static_assert(std::is_same_v<NBaroMonitorApi::CRedundantInputDataBahrsV2, CBarometerMonitorBahrsV2::RedundantInputData>, "Error: CBarometerMonitorBahrsV2 mismatch of input type declarations.");
static_assert(std::is_same_v<NBaroMonitorApi::COutputData, CBarometerMonitorBahrsV2::OutputData>, "Error: CBarometerMonitorBahrsV2 mismatch of output type declarations.");

static_assert(std::is_same_v<NBaroMonitorApi::CRedundantInputDataBahrsV3, CBarometerMonitorBahrsV3::RedundantInputData>, "Error: CBarometerMonitorBahrsV3 mismatch of input type declarations.");
static_assert(std::is_same_v<NBaroMonitorApi::COutputData, CBarometerMonitorBahrsV3::OutputData>, "Error: CBarometerMonitorBahrsV3 mismatch of output type declarations.");
