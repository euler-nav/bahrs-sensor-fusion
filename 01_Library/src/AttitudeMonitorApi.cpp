/// @file AttitudeMonitorApi.cpp
/// @brief Implementation of the API class for attitude output monitor.
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "AttitudeMonitorApi.h"
#include "CAttitudeMonitor.h"

namespace NAttitudeMonitorApi
{

#ifndef _MSC_VER
  using CAttitudeMonitorType = CAttitudeMonitor;
#else
  using CAttitudeMonitorType = CAttitudeMonitorWithDebugOutput;
#endif // _MSC_VER

  static auto& getMonitorInstance()
  {
    static CAttitudeMonitorType soMonitor;
    return soMonitor;
  }

  NMonitorTypes::EMonitorState AttitudeMonitorGetState()
  {
    return getMonitorInstance().GetState();
  }

  COutputData AttitudeMonitorRun(const CRedundantInputData& korMeasurements)
  {
    return getMonitorInstance().RedundancyMonitor(korMeasurements);
  }

#ifdef _MSC_VER

  void AttitudeMonitorWriteDebugOutput()
  {
    getMonitorInstance().WriteDebugOutput();
  }

#endif // _MSC_VER
} // namespace NAttitudeMonitorApi
