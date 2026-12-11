/// @file BarometerMonitorApi.cpp
/// @brief Implementation of the barometer monitor API.
/// @copyright Copyright 2024. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "BarometerMonitorApi.h"
#include "CBarometerMonitor.h"

namespace NBaroMonitorApi
{

namespace
{

  auto& getMonitorBahrsV2()
  {
#ifndef _MSC_VER
    static CBarometerMonitorBahrsV2 soMonitor{};
#else
    static CBarometerMonitorBahrsV2 soMonitor{ "barometer_monitor_debug_output_bahrs_v2.csv" };
#endif // _MSC_VER
    return soMonitor;
  }

  auto& getMonitorBahrsV3()
  {
#ifndef _MSC_VER
    static CBarometerMonitorBahrsV3 soMonitor{};
#else
    static CBarometerMonitorBahrsV3 soMonitor{ "barometer_monitor_debug_output_bahrs_v3.csv" };
#endif // _MSC_VER
    return soMonitor;
  }

} // namespace

COutputData BarometerMonitorRun(const CRedundantInputDataBahrsV2& korMeasurements)
{
  return getMonitorBahrsV2().RedundancyMonitor(korMeasurements);
}

COutputData BarometerMonitorRun(const CRedundantInputDataBahrsV3& korMeasurements)
{
  return getMonitorBahrsV3().RedundancyMonitor(korMeasurements);
}

#ifdef _MSC_VER

void BarometerMonitorWriteDebugOutputBahrsV2()
{
  getMonitorBahrsV2().WriteDebugOutput();
}

void BarometerMonitorWriteDebugOutputBahrsV3()
{
  getMonitorBahrsV3().WriteDebugOutput();
}

#endif // _MSC_VER

} // namespace NBaroMonitorApi
