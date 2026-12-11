/// @file CVerticalChannelMonitor.h
/// @brief Declaration of the monitor class for vertical channel signals (height and velocity down).
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_VERTICAL_CHANNEL_MONITOR_API_H
#define C_VERTICAL_CHANNEL_MONITOR_API_H

#include "TSensorMonitor.h"
#include "TMonitorPolicyBase.h"
#include "VerticalChannelMonitorApi.h"

#ifdef _MSC_VER
#include "CCsvWriter.h"
#endif // _MSC_VER

class CVerticalChannelMonitorPolicy : public TMonitorPolicyBase<CVerticalChannelMonitorPolicy,
                                                                NFusionLibCommon::SVerticalChannelData,
                                                                NFusionLibCommon::ESensorId::eBahrsFilter1,
                                                                NFusionLibCommon::ESensorId::eBahrsFilter2,
                                                                NFusionLibCommon::ESensorId::eBahrsFilter3,
                                                                NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals,
                                                                100U>
{
  friend struct TMonitorPolicyBase<CVerticalChannelMonitorPolicy,
                                   NFusionLibCommon::SVerticalChannelData,
                                   NFusionLibCommon::ESensorId::eBahrsFilter1,
                                   NFusionLibCommon::ESensorId::eBahrsFilter2,
                                   NFusionLibCommon::ESensorId::eBahrsFilter3,
                                   NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals,
                                   100U>;

  static float getScalarSignalByLabelImpl(const NFusionLibCommon::SVerticalChannelData& orSensorData,
                                          NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType eSignalLabel);

  static float getSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor,
                                     NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType eSignalLabel,
                                     const CMeasurement& korMeasurement);

  static float getFilteredSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor,
                                             NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType eSignalLabel,
                                             const CScalarSignals& korFilteredSignals);

  static CParityMonitor::SParameters getParityMonitorParametersImpl(NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType eSignalLabel);
};

#ifndef _MSC_VER

using CVerticalChannelMonitor = TSensorMonitor<CVerticalChannelMonitorPolicy>;

#else

class CVerticalChannelMonitor : public TSensorMonitor<CVerticalChannelMonitorPolicy>
{
public:
  CVerticalChannelMonitor();

  void WriteDebugOutput();

private:
  class CVerticalChannelMonitorDebugWriter : public CCsvWriter
  {
  public:
    CVerticalChannelMonitorDebugWriter() = delete;
    CVerticalChannelMonitorDebugWriter(const std::string& korFilename);

    void Write(STmpMonitorData& oTmpMonitorData,
      CParityMonitorArray& orParityMonitorArray);

  protected:

  private:
    static const std::vector<std::string> koColumnNames_;
  };

  CVerticalChannelMonitorDebugWriter oDebugWriter_;
};

#endif // _MSC_VER

#endif // C_VERTICAL_CHANNEL_MONITOR_API_H
