/// @file CVerticalChannelMonitor.cpp
/// @brief Implementation of the monitor class for vertical channel signals (height and velocity down).
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CVerticalChannelMonitor.h"

static_assert(std::is_same_v<NVerticalChannelMonitorApi::CRedundantInputData, CVerticalChannelMonitor::RedundantInputData>, "Error: CVerticalChannelMonitor mismatch of input type declarations.");
static_assert(std::is_same_v<NVerticalChannelMonitorApi::COutputData, CVerticalChannelMonitor::OutputData>, "Error: CVerticalChannelMonitor mismatch of output type declarations.");

float CVerticalChannelMonitorPolicy::getScalarSignalByLabelImpl(const NFusionLibCommon::SVerticalChannelData& orSensorData,
                                                                NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType eSignalLabel)
{
  using ESignalLabels = NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType;
  float fValue = 0.0F;

  switch (eSignalLabel)
  {
  case ESignalLabels::eHeight:
    fValue = orSensorData.fHeight_;
    break;
  case ESignalLabels::eVelocityDown:
    fValue = orSensorData.fVelocityDown_;
    break;
  default:
    assert(false);
    break;
  }

  return fValue;
}

float CVerticalChannelMonitorPolicy::getSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor,
                                                           NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType eSignalLabel,
                                                           const CMeasurement& korMeasurement)
{
  (void)korMeasurement; // intentionaly unused

  float fMaxBias{ 0.0F };

  using ESignalLabels = NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType;
  using NFusionLibCommon::ESensorId;

  switch (eSignalLabel)
  {
  case ESignalLabels::eHeight:
    switch (eSensor)
    {
    case ESensorId::eBahrsFilter1:
      fMaxBias = 15.0F;
      break;
    case ESensorId::eBahrsFilter2:
      // Fall through
    case ESensorId::eBahrsFilter3:
      fMaxBias = 30.0F;
      break;
    default:
      assert(false);
      break;
    }
    break;
  case ESignalLabels::eVelocityDown:
    fMaxBias = 0.5F;
    break;
  default:
    assert(false);
    break;
  }

  return (fMaxBias * fMaxBias) / 9.0F;
}

float CVerticalChannelMonitorPolicy::getFilteredSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor,
                                                                   NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType eSignalLabel,
                                                                   const CScalarSignals& korFilteredSignals)
{
  (void)korFilteredSignals; // intentionaly unused

  float fMaxBias{ 0.0F };

  using ESignalLabels = NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType;
  using NFusionLibCommon::ESensorId;

  switch (eSignalLabel)
  {
  case ESignalLabels::eHeight:
    switch (eSensor)
    {
    case ESensorId::eBahrsFilter1:
      fMaxBias = 15.0F;
      break;
    case ESensorId::eBahrsFilter2:
      // Fall through
    case ESensorId::eBahrsFilter3:
      fMaxBias = 30.0F;
      break;
    default:
      assert(false);
      break;
    }
    break;
  case ESignalLabels::eVelocityDown:
    fMaxBias = 0.5F;
    break;
  default:
    assert(false);
    break;
  }

  return (fMaxBias * fMaxBias) / 9.0F;
}

CParityMonitor::SParameters CVerticalChannelMonitorPolicy::getParityMonitorParametersImpl(NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType eSignalLabel)
{
  CParityMonitor::SParameters oParameters;

  using ESignalLabels = NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::EnumType;

  switch (eSignalLabel)
  {
  case ESignalLabels::eHeight:
    oParameters.fDecisionThreshold2_ = 6.63F; ///< 0.01 quantile of chi2 with 1 degrees of freedom
    oParameters.fDecisionThreshold3_ = 9.21F; ///< 0.01 quantile of chi2 with 2 degrees of freedom
    oParameters.fDecisionThresholdLowpass2_ = 1e6F; ///< We set high threshold in order to ignore the low-pass filtered decision varianble
    oParameters.fDecisionThresholdLowpass3_ = 1e6F; ///< We set high threshold in order to ignore the low-pass filtered decision varianble
    oParameters.fLowpassFilterCutoffFreq_ = skfSignalSamplingFreq_; ///< We do not need smoothing as the signal comes from a Kalman filter and thus is smooth
    oParameters.fSignalSamplingFreq_ = skfSignalSamplingFreq_;
    break;
  case ESignalLabels::eVelocityDown:
    oParameters.fDecisionThreshold2_ = 6.63F; ///< 0.01 quantile of chi2 with 1 degrees of freedom
    oParameters.fDecisionThreshold3_ = 9.21F; ///< 0.01 quantile of chi2 with 2 degrees of freedom
    oParameters.fDecisionThresholdLowpass2_ = 1e6F; ///< We set high threshold in order to ignore the low-pass filtered decision varianble
    oParameters.fDecisionThresholdLowpass3_ = 1e6F; ///< We set high threshold in order to ignore the low-pass filtered decision varianble
    oParameters.fLowpassFilterCutoffFreq_ = skfSignalSamplingFreq_; ///< We do not need smoothing as the signal comes from a Kalman filter and thus is smooth
    oParameters.fSignalSamplingFreq_ = skfSignalSamplingFreq_;
    break;
  default:
    assert(false);
    break;
  }
  return oParameters;
}

#ifdef _MSC_VER

CVerticalChannelMonitor::CVerticalChannelMonitor() : oDebugWriter_("vertical_channel_monitor_debug_output.csv")
{
}

void CVerticalChannelMonitor::WriteDebugOutput()
{
  oDebugWriter_.Write(oTmpMonitorData_, oScalarParityMonitors_);
}

const std::vector<std::string> CVerticalChannelMonitor::CVerticalChannelMonitorDebugWriter::koColumnNames_{ "Detection Status Height",
                                                                                                            "Detection Status Velocity Down",

                                                                                                            "Isolation Status Height",
                                                                                                            "Isolation Status Velocity Down",

                                                                                                            "Decision Variable Height",
                                                                                                            "Decision Variable Velocity Down",

                                                                                                            "Decision Variable LowPass Height",
                                                                                                            "Decision Variable LowPass Velocity Down",

                                                                                                            "Isolated Sensor Height",
                                                                                                            "Isolated Sensor Velocity Down" };

CVerticalChannelMonitor::CVerticalChannelMonitorDebugWriter::CVerticalChannelMonitorDebugWriter(const std::string& korFilename) : CCsvWriter(korFilename, koColumnNames_)
{
}

void CVerticalChannelMonitor::CVerticalChannelMonitorDebugWriter::Write(STmpMonitorData& oTmpMonitorData,
  CParityMonitorArray& orParityMonitorArray)
{
  const auto koSignalLabels{ NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::GetSensorLabels() };

  CDetectionResults& orDetectionResults = oTmpMonitorData.oDetectionResults_;

  for (EScalarSignals eLabel : koSignalLabels)
  {
    oFile_ << static_cast<int>(orDetectionResults[eLabel]) << ';';
  }

  CIsolationResults& orIsolationResults = oTmpMonitorData.oIsolationResults_;

  for (EScalarSignals eLabel : koSignalLabels)
  {
    oFile_ << static_cast<int>(orIsolationResults[eLabel]) << ';';
  }

  for (EScalarSignals eLabel : koSignalLabels)
  {
    oFile_ << orParityMonitorArray[eLabel].GetLatestDecisionVariable() << ';';
  }

  for (EScalarSignals eLabel : koSignalLabels)
  {
    oFile_ << orParityMonitorArray[eLabel].GetLatestDecisionVariableFilteredSignal() << ';';
  }

  CFaultySensorIndices& orFaultySensorIndices = oTmpMonitorData.oFaultySensorIndices_;

  for (EScalarSignals eLabel : koSignalLabels)
  {
    oFile_ << orFaultySensorIndices[eLabel] << ';';
  }

  oFile_ << std::endl;
}

#endif // _MSC_VER
