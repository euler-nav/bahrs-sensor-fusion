/// @file CAttitudeMonitor.cpp
/// @brief Implementation of the monitor class for attitude output.
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CAttitudeMonitor.h"
#include "NavigationUtilities.h"
#include <cmath>

static_assert(std::is_same_v<NAttitudeMonitorApi::CRedundantInputData, CAttitudeMonitor::RedundantInputData>, "Error: CAttitudeMonitor mismatch of input type declarations.");
static_assert(std::is_same_v<NAttitudeMonitorApi::COutputData, CAttitudeMonitor::OutputData>, "Error: CAttitudeMonitor mismatch of output type declarations.");

float CAttitudeMonitorPolicy::getScalarSignalByLabelImpl(const NFusionLibCommon::SAttitudeOutputData& orSensorData,
                                                         NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType eSignalLabel)
{
  using ESignalLabels = NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType;
  float fValue = 0.0F;

  switch (eSignalLabel)
  {
  case ESignalLabels::eRoll:
    fValue = orSensorData.fRoll_;
    break;
  case ESignalLabels::ePitch:
    fValue = orSensorData.fPitch_;
    break;
  default:
    assert(false);
    break;
  }

  return fValue;
}

float CAttitudeMonitorPolicy::getSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor,
                                                    NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType eSignalLabel,
                                                    const CMeasurement& korMeasurement)
{
  (void)korMeasurement; // intentionaly unused

  float fMaxBias{ 0.0F };

  using ESignalLabels = NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType;
  using NFusionLibCommon::ESensorId;

  switch (eSignalLabel)
  {
  case ESignalLabels::eRoll:
    // fallthrough
  case ESignalLabels::ePitch:
    switch (eSensor)
    {
    case ESensorId::eBahrsFilter1:
      fMaxBias = 0.0524F;
      break;
    case ESensorId::eBahrsFilter2:
      // Fall through
    case ESensorId::eBahrsFilter3:
      fMaxBias = 0.0873F;
      break;
    default:
      assert(false);
      break;
    }
    break;
  default:
    assert(false);
    break;
  }

  return (fMaxBias * fMaxBias) / 9.0F;
}

float CAttitudeMonitorPolicy::getFilteredSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor,
                                                            NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType eSignalLabel,
                                                            const CScalarSignals& korFilteredSignals)
{
  (void)korFilteredSignals; // intentionaly unused

  float fMaxBias{ 0.0F };

  using ESignalLabels = NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType;
  using NFusionLibCommon::ESensorId;

  switch (eSignalLabel)
  {
  case ESignalLabels::eRoll:
    // fallthrough
  case ESignalLabels::ePitch:
    switch (eSensor)
    {
    case ESensorId::eBahrsFilter1:
      fMaxBias = 0.0524F;
      break;
    case ESensorId::eBahrsFilter2:
      // Fall through
    case ESensorId::eBahrsFilter3:
      fMaxBias = 0.0873F;
      break;
    default:
      assert(false);
      break;
    }
    break;
  default:
    assert(false);
    break;
  }

  return (fMaxBias * fMaxBias) / 9.0F;
}

CParityMonitor::SParameters CAttitudeMonitorPolicy::getParityMonitorParametersImpl(NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType eSignalLabel)
{
  CParityMonitor::SParameters oParameters;

  using ESignalLabels = NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType;

  switch (eSignalLabel)
  {
  case ESignalLabels::eRoll:
    // fallthrough
  case ESignalLabels::ePitch:
    oParameters.fDecisionThreshold2_ = 6.63F; ///< 0.01 quantile of chi2 with 1 degrees of freedom
    oParameters.fDecisionThreshold3_ = 9.21F; ///< 0.01 quantile of chi2 with 2 degrees of freedom
    oParameters.fDecisionThresholdLowpass2_ = 1e6F; ///< We set high threshold in order to ignore the low-pass filtered decision varianble
    oParameters.fDecisionThresholdLowpass3_ = 1e6F; ///< We set high threshold in order to ignore the low-pass filtered decision varianble
    oParameters.fLowpassFilterCutoffFreq_ = skfSignalSamplingFreq_; ///< We do not need smoothing as attitude comes from a Kalman filter and thus is smooth
    oParameters.fSignalSamplingFreq_ = skfSignalSamplingFreq_;
    break;
  default:
    assert(false);
    break;
  }
  return oParameters;
}

CAttitudeMonitor::RedundantInputData CAttitudeMonitor::preprocessInputData(const RedundantInputData& korMeasurements) const
{
  RedundantInputData oMeasurements{ korMeasurements };
  const auto koLabels{ NMonitorTypes::SRedundantSensorDataArrayTemplate::GetSensorLabels() };
  uint32_t uValidMeasurementCount{ 0U };
  std::array<RedundantInputData::DataType, RedundantInputData::skiMaxRedundantMeasurementCount_> oTmpData{};

  // Collect valid measurements in a temporary array for convenience
  for (ERedundantSensorLabels eLabel : koLabels)
  {
    auto oMeasurement = oMeasurements.Get(eLabel);

    if (oMeasurement.bValid_)
    {
      oTmpData[uValidMeasurementCount] = oMeasurement;
      ++uValidMeasurementCount;      
    }
  }

  // Angle adjustment may be needed if we have more than one valid measurement.
  if (uValidMeasurementCount > 1U)
  {
    bool bNeedEuler312{ true };

    for (uint32_t uIndex = 0U; uIndex < uValidMeasurementCount; ++uIndex)
    {
      // We switch to Euler 3-1-2 if all pitch measurements are above the threshold
      if (std::abs(oTmpData[uIndex].fPitch_) <= skfPitchThreshold_)
      {
        bNeedEuler312 = false;
        break;
      }
    }

    if (bNeedEuler312)
    {
      // We need to convert to Euler 3-1-2
      for (uint32_t uIndex = 0U; uIndex < uValidMeasurementCount; ++uIndex)
      {
        NNavigationUtilities::SEulerAngles oEulerAngles;
        oEulerAngles.fRoll_ = oTmpData[uIndex].fRoll_;
        oEulerAngles.fPitch_ = oTmpData[uIndex].fPitch_;
        oEulerAngles.fYaw_ = 0.0F;

        auto oEulerAngles312 = NNavigationUtilities::EulerAnglesToEulerAngles312(oEulerAngles);
        oTmpData[uIndex].fRoll_ = oEulerAngles312.fRoll_;
        oTmpData[uIndex].fPitch_ = oEulerAngles312.fPitch_;
      }
    }

    // Now we need to handle range roll-overs
    for (uint32_t uIndex = 1U; uIndex < uValidMeasurementCount; ++uIndex)
    {
      using CConstants = NNavigationUtilities::CMathConstants;

      auto adjustAngle = [](float& frAngle, float fReferenceAngle)
        {
          float fDelta = frAngle - fReferenceAngle;

          if (std::abs(fDelta) > CConstants::skfPi_)
          {
            fDelta = ::fmodf(fDelta + CConstants::skfPi_, CConstants::skfTwoPi_);

            if (fDelta < 0.0F)
            {
              fDelta += CConstants::skfTwoPi_;
            }

            fDelta -= CConstants::skfPi_;
            frAngle = fReferenceAngle + fDelta;
          }
        };


      bNeedEuler312 ? adjustAngle(oTmpData[uIndex].fPitch_, oTmpData[0].fPitch_) :
                      adjustAngle(oTmpData[uIndex].fRoll_, oTmpData[0].fRoll_);
    }

    // Update the measurements
    for (uint32_t uIndex = 0U; uIndex < uValidMeasurementCount; ++uIndex)
    {
      oMeasurements.Set(oTmpData[uIndex]);
    }
  }

  return oMeasurements;
}

#ifdef _MSC_VER

CAttitudeMonitorWithDebugOutput::CAttitudeMonitorWithDebugOutput() : oDebugWriter_("attitude_monitor_debug_output.csv")
{
}

void CAttitudeMonitorWithDebugOutput::WriteDebugOutput()
{
  oDebugWriter_.Write(oTmpMonitorData_, oScalarParityMonitors_);
}

const vector<string> CAttitudeMonitorWithDebugOutput::CAttitudeMonitorDebugWriter::koColumnNames_{ "Detection Status Roll",
                                                                                    "Detection Status Pitch",

                                                                                    "Isolation Status Roll",
                                                                                    "Isolation Status Pitch",

                                                                                    "Decision Variable Roll",
                                                                                    "Decision Variable Pitch",

                                                                                    "Decision Variable LowPass Roll",
                                                                                    "Decision Variable LowPass Pitch",

                                                                                    "Isolated Sensor Roll",
                                                                                    "Isolated Sensor Pitch" };

CAttitudeMonitorWithDebugOutput::CAttitudeMonitorDebugWriter::CAttitudeMonitorDebugWriter(const string& korFilename) : CCsvWriter(korFilename, koColumnNames_)
{
}

void CAttitudeMonitorWithDebugOutput::CAttitudeMonitorDebugWriter::Write(STmpMonitorData& oTmpMonitorData,
                                                                         CParityMonitorArray& orParityMonitorArray)
{
  const auto koSignalLabels{ NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::GetSensorLabels() };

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

  oFile_ << endl;
}

#endif // _MSC_VER
