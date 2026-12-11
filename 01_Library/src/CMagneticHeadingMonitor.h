/// @file CMagneticHeadingMonitor.h
/// @brief Declaration of the monitor class for magnetic heading output.
/// @copyright Copyright 2026 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_MAGNETIC_HEADING_MONITOR_H
#define C_MAGNETIC_HEADING_MONITOR_H

#include "TSensorMonitor.h"
#include "TMonitorPolicyBase.h"
#include "MagneticHeadingMonitorApi.h"
#include "CMathConstants.h"
#include <cmath>

#ifdef _MSC_VER
#include "CCsvWriter.h"
#endif // _MSC_VER

enum class EHardwareVersion
{
  eBahrsV2,
  eBahrsV3
};

namespace NMagneticHeadingMonitor::NInternal
{
  float normalizeHeading(float fHeading);
  void adjustHeadingToReference(float& frHeading, float fReferenceHeading);
} // namespace NMagneticHeadingMonitor::NInternal

template<EHardwareVersion THardwareVersion>
class CMagneticHeadingMonitorPolicy : public TMonitorPolicyBase<CMagneticHeadingMonitorPolicy<THardwareVersion>,
                                                                NFusionLibCommon::SMagneticHeadingData,
                                                                NFusionLibCommon::ESensorId::eMagneticHeadingFilter1,
                                                                NFusionLibCommon::ESensorId::eMagneticHeadingFilter2,
                                                                NFusionLibCommon::ESensorId::eMagneticHeadingFilter3,
                                                                NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal,
                                                                10U>
{
public:
  using CBaseClass =  TMonitorPolicyBase<CMagneticHeadingMonitorPolicy<THardwareVersion>,
                                                                       NFusionLibCommon::SMagneticHeadingData,
                                                                       NFusionLibCommon::ESensorId::eMagneticHeadingFilter1,
                                                                       NFusionLibCommon::ESensorId::eMagneticHeadingFilter2,
                                                                       NFusionLibCommon::ESensorId::eMagneticHeadingFilter3,
                                                                       NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal,
                                                                       10U>;

  using typename CBaseClass::CMeasurement;
  using typename CBaseClass::CScalarSignals;

private:
  friend CBaseClass;

  using CBaseClass::skeSensorId1_;
  using CBaseClass::skeSensorId2_;
  using CBaseClass::skeSensorId3_;
  using CBaseClass::skfSignalSamplingFreq_;

  static float getScalarSignalByLabelImpl(const NFusionLibCommon::SMagneticHeadingData& orSensorData,
                                          NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::EnumType eSignalLabel);

  static float getSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor,
                                     NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::EnumType eSignalLabel,
                                     const CMeasurement& korMeasurement);

  static float getFilteredSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor,
                                             NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::EnumType eSignalLabel,
                                             const CScalarSignals& korFilteredSignals);

  static CParityMonitor::SParameters getParityMonitorParametersImpl(NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::EnumType eSignalLabel);

  static constexpr EHardwareVersion skeHardwareVersion_{ THardwareVersion };
};

template<EHardwareVersion THardwareVersion>
class CMagneticHeadingMonitor : public TSensorMonitor<CMagneticHeadingMonitorPolicy<THardwareVersion>>
{
public:
  using CBaseClass = TSensorMonitor<CMagneticHeadingMonitorPolicy<THardwareVersion>>;
  using RedundantInputData = typename CBaseClass::RedundantInputData;
  using OutputData = typename CBaseClass::OutputData;

  /// @brief Run redundancy-based magnetic heading signal check.
  /// @param korMeasurements Input redundant measurements.
  /// @return Output magnetic heading data with integrity information.
  OutputData RedundancyMonitor(const RedundantInputData& korMeasurements);

protected:
  using TSensorMonitor<CMagneticHeadingMonitorPolicy<THardwareVersion>>::RedundancyMonitor;

  using typename CBaseClass::CDetectionResults;
  using typename CBaseClass::CIsolationResults;
  using typename CBaseClass::EScalarSignals;
  using typename CBaseClass::CFaultySensorIndices;
  using typename CBaseClass::ERedundantSensorLabels;

  /// @brief Preprocess redundant magnetic heading data to ensure proper handling of heading wrap-around.
  ///
  /// ## Function design
  /// 
  /// ### Zero or one valid input measurement
  /// The function SHALL return the input data unchanged.
  /// 
  /// ### Two or three valid input measurements
  /// -# The function SHALL adjust subsequent heading measurements to be within plus or minus pi radians
  ///    of the first valid heading to avoid false failures due to wrap-around at 0/2*pi boundary.
  /// -# The function SHALL return the input data with adjusted angles.
  RedundantInputData preprocessInputData(const RedundantInputData& korMeasurements) const override;

  friend class CMagneticHeadingMonitorTest;
};

template<EHardwareVersion THardwareVersion>
typename CMagneticHeadingMonitor<THardwareVersion>::OutputData CMagneticHeadingMonitor<THardwareVersion>::RedundancyMonitor(const RedundantInputData& korMeasurements)
{
  auto oOutput = TSensorMonitor<CMagneticHeadingMonitorPolicy<THardwareVersion>>::RedundancyMonitor(korMeasurements);

  if (oOutput.GetSignal(EScalarSignals::eMagneticHeading).bValid_)
  {
    oOutput.GetSignal(EScalarSignals::eMagneticHeading).fSignal_ =
      NMagneticHeadingMonitor::NInternal::normalizeHeading(oOutput.GetSignal(EScalarSignals::eMagneticHeading).fSignal_);
  }

  return oOutput;
}

template<EHardwareVersion THardwareVersion>
typename CMagneticHeadingMonitor<THardwareVersion>::RedundantInputData CMagneticHeadingMonitor<THardwareVersion>::preprocessInputData(const RedundantInputData& korMeasurements) const
{
  RedundantInputData oMeasurements{ korMeasurements };
  const auto koLabels{ NMonitorTypes::SRedundantSensorDataArrayTemplate::GetSensorLabels() };
  uint32_t uValidMeasurementCount{ 0U };
  std::array<typename RedundantInputData::DataType, RedundantInputData::skiMaxRedundantMeasurementCount_> oTmpData{};

  for (ERedundantSensorLabels eLabel : koLabels)
  {
    auto oMeasurement = oMeasurements.Get(eLabel);

    if (oMeasurement.bValid_)
    {
      oTmpData[uValidMeasurementCount] = oMeasurement;
      ++uValidMeasurementCount;
    }
  }

  if (uValidMeasurementCount > 1U)
  {
    for (uint32_t uIndex = 1U; uIndex < uValidMeasurementCount; ++uIndex)
    {
      NMagneticHeadingMonitor::NInternal::adjustHeadingToReference(oTmpData[uIndex].fMagneticHeading_, oTmpData[0].fMagneticHeading_);
    }

    for (uint32_t uIndex = 0U; uIndex < uValidMeasurementCount; ++uIndex)
    {
      oMeasurements.Set(oTmpData[uIndex]);
    }
  }

  return oMeasurements;
}

#ifndef _MSC_VER

using CMagneticHeadingMonitorBahrsV2 = CMagneticHeadingMonitor<EHardwareVersion::eBahrsV2>;
using CMagneticHeadingMonitorBahrsV3 = CMagneticHeadingMonitor<EHardwareVersion::eBahrsV3>;

#else

template<EHardwareVersion THardwareVersion>
class CMagneticHeadingMonitorWithDebugOutput : public CMagneticHeadingMonitor<THardwareVersion>
{
public:
  CMagneticHeadingMonitorWithDebugOutput(const char* kcpDebugCsvFilename) : oDebugWriter_(kcpDebugCsvFilename)
  {
  }

  void WriteDebugOutput()
  {
    oDebugWriter_.Write(this->oTmpMonitorData_, this->oScalarParityMonitors_);
  }

private:
  using CBaseClass = CMagneticHeadingMonitor<THardwareVersion>;

  class CMagneticHeadingMonitorDebugWriter : public CCsvWriter
  {
  public:
    CMagneticHeadingMonitorDebugWriter() = delete;
    CMagneticHeadingMonitorDebugWriter(const std::string& korFilename);

    void Write(typename CBaseClass::STmpMonitorData& oTmpMonitorData,
               typename CBaseClass::CParityMonitorArray& orParityMonitorArray);

  protected:

  private:
    static const std::vector<std::string> koColumnNames_;
  };

  CMagneticHeadingMonitorDebugWriter oDebugWriter_;
};

using CMagneticHeadingMonitorBahrsV2 = CMagneticHeadingMonitorWithDebugOutput<EHardwareVersion::eBahrsV2>;
using CMagneticHeadingMonitorBahrsV3 = CMagneticHeadingMonitorWithDebugOutput<EHardwareVersion::eBahrsV3>;

template<EHardwareVersion THardwareVersion>
const std::vector<std::string> CMagneticHeadingMonitorWithDebugOutput<THardwareVersion>::CMagneticHeadingMonitorDebugWriter::koColumnNames_{
  "Detection Status Magnetic Heading",
  "Isolation Status Magnetic Heading",
  "Decision Variable Magnetic Heading",
  "Decision Variable LowPass Magnetic Heading",
  "Isolated Sensor Magnetic Heading"
};

template<EHardwareVersion THardwareVersion>
CMagneticHeadingMonitorWithDebugOutput<THardwareVersion>::CMagneticHeadingMonitorDebugWriter::CMagneticHeadingMonitorDebugWriter(
  const std::string& korFilename)
  : CCsvWriter(korFilename, koColumnNames_)
{
}

template<EHardwareVersion THardwareVersion>
void CMagneticHeadingMonitorWithDebugOutput<THardwareVersion>::CMagneticHeadingMonitorDebugWriter::Write(
  typename CBaseClass::STmpMonitorData& oTmpMonitorData,
  typename CBaseClass::CParityMonitorArray& orParityMonitorArray)
{
  using EScalarSignals = NMagneticHeadingMonitorApi::COutputData::EScalarSignals;

  oFile_ << static_cast<int>(oTmpMonitorData.oDetectionResults_[EScalarSignals::eMagneticHeading]) << ';';
  oFile_ << static_cast<int>(oTmpMonitorData.oIsolationResults_[EScalarSignals::eMagneticHeading]) << ';';
  oFile_ << orParityMonitorArray[EScalarSignals::eMagneticHeading].GetLatestDecisionVariable() << ';';
  oFile_ << orParityMonitorArray[EScalarSignals::eMagneticHeading].GetLatestDecisionVariableFilteredSignal() << ';';
  oFile_ << oTmpMonitorData.oFaultySensorIndices_[EScalarSignals::eMagneticHeading] << ';';
  oFile_ << std::endl;
}

#endif // _MSC_VER

template<EHardwareVersion THardwareVersion>
float CMagneticHeadingMonitorPolicy<THardwareVersion>::getScalarSignalByLabelImpl(const NFusionLibCommon::SMagneticHeadingData& orSensorData,
                                                                                  NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::EnumType eSignalLabel)
{
  using ESignalLabels = NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::EnumType;
  float fValue = 0.0F;

  switch (eSignalLabel)
  {
  case ESignalLabels::eMagneticHeading:
    fValue = orSensorData.fMagneticHeading_;
    break;
  default:
    assert(false);
    break;
  }

  return fValue;
}

/// Magnetic heading monitor variance parameters per filter instance.
/// These are initial pragmatic placeholder values based on attitude-monitor angular-output limits.
template<NFusionLibCommon::ESensorId FilterId, EHardwareVersion HardwareVersion> struct SMagneticHeadingMonitorParameters;

/// Magnetic heading monitor parameters specialization for BAHRS V2 Filter 1.
template<>
struct SMagneticHeadingMonitorParameters<NFusionLibCommon::ESensorId::eMagneticHeadingFilter1, EHardwareVersion::eBahrsV2>
{
  static constexpr float skfMaxBias_{ 4.0F * NNavigationUtilities::CMathConstants::skfDegToRad_ };
};

/// Magnetic heading monitor parameters specialization for BAHRS V2 Filter 2.
template<>
struct SMagneticHeadingMonitorParameters<NFusionLibCommon::ESensorId::eMagneticHeadingFilter2, EHardwareVersion::eBahrsV2>
{
  static constexpr float skfMaxBias_{ 8.0F * NNavigationUtilities::CMathConstants::skfDegToRad_ };
};

/// Magnetic heading monitor parameters specialization for BAHRS V2 Filter 3.
template<>
struct SMagneticHeadingMonitorParameters<NFusionLibCommon::ESensorId::eMagneticHeadingFilter3, EHardwareVersion::eBahrsV2>
{
  static constexpr float skfMaxBias_{ 8.0F * NNavigationUtilities::CMathConstants::skfDegToRad_ };
};

/// Magnetic heading monitor parameters specialization for BAHRS V3 Filter 1.
template<>
struct SMagneticHeadingMonitorParameters<NFusionLibCommon::ESensorId::eMagneticHeadingFilter1, EHardwareVersion::eBahrsV3>
{
  static constexpr float skfMaxBias_{ 4.0F * NNavigationUtilities::CMathConstants::skfDegToRad_ };
};

/// Magnetic heading monitor parameters specialization for BAHRS V3 Filter 2.
template<>
struct SMagneticHeadingMonitorParameters<NFusionLibCommon::ESensorId::eMagneticHeadingFilter2, EHardwareVersion::eBahrsV3>
{
  static constexpr float skfMaxBias_{ 4.0F * NNavigationUtilities::CMathConstants::skfDegToRad_ };
};

/// Magnetic heading monitor parameters specialization for BAHRS V3 Filter 3.
template<>
struct SMagneticHeadingMonitorParameters<NFusionLibCommon::ESensorId::eMagneticHeadingFilter3, EHardwareVersion::eBahrsV3>
{
  static constexpr float skfMaxBias_{ 4.0F * NNavigationUtilities::CMathConstants::skfDegToRad_ };
};

  
template<EHardwareVersion THardwareVersion>
float CMagneticHeadingMonitorPolicy<THardwareVersion>::getSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor,
                                                                             NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::EnumType eSignalLabel,
                                                                             const CMeasurement& korMeasurement)
{
  // Unused parameters
  (void)korMeasurement;
  (void)eSignalLabel;

  float fMaxBias{ 0.0F };

  switch (eSensor)
  {
  case skeSensorId1_:
    fMaxBias = SMagneticHeadingMonitorParameters<skeSensorId1_, skeHardwareVersion_>::skfMaxBias_;
    break;
  case skeSensorId2_:
    fMaxBias = SMagneticHeadingMonitorParameters<skeSensorId2_, skeHardwareVersion_>::skfMaxBias_;
    break;
  case skeSensorId3_:
    fMaxBias = SMagneticHeadingMonitorParameters<skeSensorId3_, skeHardwareVersion_>::skfMaxBias_;
    break;
  default:
    assert(false);
    break;
  }

  return (fMaxBias * fMaxBias) / 9.0F;
}

template<EHardwareVersion THardwareVersion>
float CMagneticHeadingMonitorPolicy<THardwareVersion>::getFilteredSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor,
                                                                                     NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::EnumType eSignalLabel,
                                                                                     const CScalarSignals& korFilteredSignals)
{
  // Unused parameters
  (void)korFilteredSignals;
  (void)eSignalLabel;

  float fMaxBias{ 0.0F };

  switch (eSensor)
  {
  case skeSensorId1_:
    fMaxBias = SMagneticHeadingMonitorParameters<skeSensorId1_, skeHardwareVersion_>::skfMaxBias_;
    break;
  case skeSensorId2_:
    fMaxBias = SMagneticHeadingMonitorParameters<skeSensorId2_, skeHardwareVersion_>::skfMaxBias_;
    break;
  case skeSensorId3_:
    fMaxBias = SMagneticHeadingMonitorParameters<skeSensorId3_, skeHardwareVersion_>::skfMaxBias_;
    break;
  default:
    assert(false);
    break;
  }

  return (fMaxBias * fMaxBias) / 9.0F;
}

template<EHardwareVersion THardwareVersion>
CParityMonitor::SParameters CMagneticHeadingMonitorPolicy<THardwareVersion>::getParityMonitorParametersImpl(NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::EnumType eSignalLabel)
{
  // Unused parameter
  (void)eSignalLabel;

  CParityMonitor::SParameters oParameters;

  oParameters.fDecisionThreshold2_ = 6.63F; ///< 0.01 quantile of chi2 with 1 degrees of freedom
  oParameters.fDecisionThreshold3_ = 9.21F; ///< 0.01 quantile of chi2 with 2 degrees of freedom
  oParameters.fDecisionThresholdLowpass2_ = 1e6F; ///< Set high threshold to ignore the low-pass filtered decision variable
  oParameters.fDecisionThresholdLowpass3_ = 1e6F; ///< Set high threshold to ignore the low-pass filtered decision variable
  oParameters.fLowpassFilterCutoffFreq_ = skfSignalSamplingFreq_;
  oParameters.fSignalSamplingFreq_ = skfSignalSamplingFreq_;

  return oParameters;
}

#endif // C_MAGNETIC_HEADING_MONITOR_H
