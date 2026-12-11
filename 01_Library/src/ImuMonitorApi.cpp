/// @file ImuMonitorApi.cpp
/// @brief Implementation of the IMU monitor API.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "ImuMonitorApi.h"
#include "CImuMonitor.h"

namespace NImuMonitorApi
{

namespace
{

  auto& getMonitorBahrsV2()
  {
#ifndef _MSC_VER
    static CImuMonitorBahrsV2 soMonitor{};
#else
    static CImuMonitorBahrsV2 soMonitor{ "imu_monitor_debug_output_bahrs_v2.csv" };
#endif // _MSC_VER
    return soMonitor;
  }

  auto& getMonitorBahrsV3()
  {
#ifndef _MSC_VER
    static CImuMonitorBahrsV3 soMonitor{};
#else
    static CImuMonitorBahrsV3 soMonitor{ "imu_monitor_debug_output_bahrs_v3.csv" };
#endif // _MSC_VER
    return soMonitor;
  }

} // namespace

COutputData ImuMonitorRun(const CRedundantInputDataBahrsV2& korMeasurements)
{
  return getMonitorBahrsV2().RedundancyMonitor(korMeasurements);
}

COutputData ImuMonitorRun(const CRedundantInputDataBahrsV3& korMeasurements)
{
  return getMonitorBahrsV3().RedundancyMonitor(korMeasurements);
}

#ifdef _MSC_VER

void ImuMonitorWriteDebugOutputBahrsV2()
{
  getMonitorBahrsV2().WriteDebugOutput();
}

void ImuMonitorWriteDebugOutputBahrsV3()
{
  getMonitorBahrsV3().WriteDebugOutput();
}

#endif // _MSC_VER

} // namespace NImuMonitorApi
