/// @file VerticalChannelMonitorApi.cpp
/// @brief Implementation of the API class for a vertical channel (height and velocity down) monitor.
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "VerticalChannelMonitorApi.h"
#include "CVerticalChannelMonitor.h"

namespace NVerticalChannelMonitorApi
{
  static CVerticalChannelMonitor& getMonitorInstance()
  {
    static CVerticalChannelMonitor soMonitor;
    return soMonitor;
  }

  NMonitorTypes::EMonitorState VerticalChannelMonitorGetState()
  {
    return getMonitorInstance().GetState();
  }

  COutputData VerticalChannelMonitorRun(const CRedundantInputData& korMeasurements)
  {
    return getMonitorInstance().RedundancyMonitor(korMeasurements);
  }

#ifdef _MSC_VER

  void VerticalChannelMonitorWriteDebugOutput()
  {
    getMonitorInstance().WriteDebugOutput();
  }

#endif // _MSC_VER
} // namespace NVerticalChannelMonitorApi
