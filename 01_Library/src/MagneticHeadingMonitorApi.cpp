/// @file MagneticHeadingMonitorApi.cpp
/// @brief Implementation of the API class for magnetic heading output monitor.
/// @copyright Copyright 2026 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "MagneticHeadingMonitorApi.h"
#include "CMagneticHeadingMonitor.h"

namespace NMagneticHeadingMonitorApi
{

namespace NBahrsV2
{

  namespace
  {
    auto& getMonitorInstance()
    {
#ifndef _MSC_VER
      static CMagneticHeadingMonitorBahrsV2 soMonitor{};
#else
      static CMagneticHeadingMonitorBahrsV2 soMonitor{ "magnetic_heading_monitor_debug_output_bahrs_v2.csv" };
#endif // _MSC_VER
      return soMonitor;
    }
  } // namespace

  NMonitorTypes::EMonitorState MagneticHeadingMonitorGetState()
  {
    return getMonitorInstance().GetState();
  }

  COutputData MagneticHeadingMonitorRun(const CRedundantInputData& korMeasurements)
  {
    return getMonitorInstance().RedundancyMonitor(korMeasurements);
  }

#ifdef _MSC_VER

    void MagneticHeadingMonitorWriteDebugOutput()
    {
      getMonitorInstance().WriteDebugOutput();
    }

#endif // _MSC_VER

} // namespace NBahrsV2

namespace NBahrsV3
{

  namespace
  {
    auto& getMonitorInstance()
    {
#ifndef _MSC_VER
      static CMagneticHeadingMonitorBahrsV3 soMonitor{};
#else
      static CMagneticHeadingMonitorBahrsV3 soMonitor{ "magnetic_heading_monitor_debug_output_bahrs_v3.csv" };
#endif // _MSC_VER
      return soMonitor;
    }
  } // namespace

  NMonitorTypes::EMonitorState MagneticHeadingMonitorGetState()
  {
    return getMonitorInstance().GetState();
  }

  COutputData MagneticHeadingMonitorRun(const CRedundantInputData& korMeasurements)
  {
    return getMonitorInstance().RedundancyMonitor(korMeasurements);
  }

#ifdef _MSC_VER

    void MagneticHeadingMonitorWriteDebugOutput()
    {
      getMonitorInstance().WriteDebugOutput();
    }

#endif // _MSC_VER

} // namespace NBahrsV3

} // namespace NMagneticHeadingMonitorApi
