/// @file CBarometerMonitor.h
/// @brief Declaration of the barometer monitor class.
/// @copyright Copyright 2024. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_BAROMETER_MONITOR_H
#define C_BAROMETER_MONITOR_H

#include "TSensorMonitor.h"
#include "TMonitorPolicyBase.h"
#include "BarometerMonitorApi.h"

#ifdef _MSC_VER
#include "CCsvWriter.h"
#endif // _MSC_VER

template<NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
class CBarometerMonitorPolicy : public TMonitorPolicyBase<CBarometerMonitorPolicy<SensorId1, SensorId2, SensorId3>,
                                                          NFusionLibCommon::SBarometerData,
                                                          SensorId1,
                                                          SensorId2,
                                                          SensorId3,
                                                          NBaroMonitorApi::SArrayLabeledByPressureSignal,
                                                          25U>
{
public:
  using CBaseClass = TMonitorPolicyBase<CBarometerMonitorPolicy<SensorId1, SensorId2, SensorId3>,
                                        NFusionLibCommon::SBarometerData,
                                        SensorId1,
                                        SensorId2,
                                        SensorId3,
                                        NBaroMonitorApi::SArrayLabeledByPressureSignal,
                                        25U>;

  using typename CBaseClass::EScalarSignalLabels;
  using typename CBaseClass::CMeasurement;
  using typename CBaseClass::CScalarSignals;

  using CBaseClass::skeSensorId1_;
  using CBaseClass::skeSensorId2_;
  using CBaseClass::skeSensorId3_;

private:
  friend CBaseClass;
  using CBaseClass::skfSignalSamplingFreq_;

  static float getScalarSignalByLabelImpl(const NFusionLibCommon::SBarometerData& orSensorData, NBaroMonitorApi::SArrayLabeledByPressureSignal::EnumType eSignalLabel);

  static float getSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor, NBaroMonitorApi::SArrayLabeledByPressureSignal::EnumType eSignalLabel, const CMeasurement& korMeasurement);

  static float getFilteredSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor, NBaroMonitorApi::SArrayLabeledByPressureSignal::EnumType eSignalLabel, const CScalarSignals& korFilteredSignals);

  static CParityMonitor::SParameters getParityMonitorParametersImpl(NBaroMonitorApi::SArrayLabeledByPressureSignal::EnumType eSignalLabel);
};

using CBarometerMonitorPolicyBahrsV2 = CBarometerMonitorPolicy<NFusionLibCommon::ESensorId::eBmp384,
                                                               NFusionLibCommon::ESensorId::eIcm20789Baro1,
                                                               NFusionLibCommon::ESensorId::eIcm20789Baro2>;

using CBarometerMonitorPolicyBahrsV3 = CBarometerMonitorPolicy<NFusionLibCommon::ESensorId::eIcp20100,
                                                               NFusionLibCommon::ESensorId::eBmp384,
                                                               NFusionLibCommon::ESensorId::eLps22>;

#ifndef _MSC_VER

using CBarometerMonitorBahrsV2 = TSensorMonitor<CBarometerMonitorPolicyBahrsV2>;
using CBarometerMonitorBahrsV3 = TSensorMonitor<CBarometerMonitorPolicyBahrsV3>;

#else

template<class BaroMonitorPolicy>
class CBarometerMonitorBase : public TSensorMonitor<BaroMonitorPolicy>
{
public:
  CBarometerMonitorBase(const char* kcpDebugCsvFilename) : oDebugWriter_(kcpDebugCsvFilename)
  {
  }

  void WriteDebugOutput()
  {
    oDebugWriter_.Write(this->oTmpMonitorData_, this->oScalarParityMonitors_);
  }

private:
  using CBaseClass = TSensorMonitor<BaroMonitorPolicy>;
  using typename CBaseClass::CDetectionResults;
  using typename CBaseClass::CIsolationResults;
  using typename CBaseClass::EScalarSignals;
  using typename CBaseClass::CFaultySensorIndices;

  class CBarometerMonitorDebugWriter : public CCsvWriter
  {
  public:
    CBarometerMonitorDebugWriter() = delete;
    CBarometerMonitorDebugWriter(const string& korFilename) : CCsvWriter(korFilename, getColumnNames())
    {
    }

    void Write(typename CBaseClass::STmpMonitorData& oTmpMonitorData,
               typename CBaseClass::CParityMonitorArray& orParityMonitorArray)
    {
      oFile_ << static_cast<int>(oTmpMonitorData.oDetectionResults_[EScalarSignals::ePressure]) << ';';
      oFile_ << static_cast<int>(oTmpMonitorData.oIsolationResults_[EScalarSignals::ePressure]) << ';';
      oFile_ << orParityMonitorArray[EScalarSignals::ePressure].GetLatestDecisionVariable() << ';';
      oFile_ << orParityMonitorArray[EScalarSignals::ePressure].GetLatestDecisionVariableFilteredSignal() << ';';
      oFile_ << static_cast<int>(oTmpMonitorData.oFaultySensorIndices_[EScalarSignals::ePressure]) << ';';
      oFile_ << endl;
    }

  private:
    static vector<string> getColumnNames()
    {
      return vector<string>{
        "Detection Status",
        "Isolation Status",
        "Decision Variable",
        "Decision Variable Lowpass",
        "Isolated Sensor" };
    }
  };

  CBarometerMonitorDebugWriter oDebugWriter_;
};

using CBarometerMonitorBahrsV2 = CBarometerMonitorBase<CBarometerMonitorPolicyBahrsV2>;
using CBarometerMonitorBahrsV3 = CBarometerMonitorBase<CBarometerMonitorPolicyBahrsV3>;

#endif // _MSC_VER

/// Barometer monitor parameters
template<NFusionLibCommon::ESensorId BaroId> struct SBaroMonitorParameters;

/// Barometer monitor parameters specialization for Bosch BMP384
template<>
struct SBaroMonitorParameters<NFusionLibCommon::ESensorId::eBmp384>
{
  static constexpr float skfNoiseStd_{ 0.24F }; // Pa / sqrt(Hz)
  static constexpr float skfMaxBias_{ 65.0F };  // Pa
};

/// Barometer monitor parameters specialization for TDK ICM20789 barometers (the first chip instance)
template<>
struct SBaroMonitorParameters<NFusionLibCommon::ESensorId::eIcm20789Baro1>
{
  static constexpr float skfNoiseStd_{ 2.0F }; // Pa / sqrt(Hz)
  static constexpr float skfMaxBias_{ 150.0F };  // Pa
};

/// Barometer monitor parameters specialization for TDK ICM20789 barometers (the second chip instance)
template<>
struct SBaroMonitorParameters<NFusionLibCommon::ESensorId::eIcm20789Baro2>
{
  static constexpr float skfNoiseStd_{ 2.0F }; // Pa / sqrt(Hz)
  static constexpr float skfMaxBias_{ 150.0F };  // Pa
};

/// Barometer monitor parameters specialization for TDK ICP20100
template<>
struct SBaroMonitorParameters<NFusionLibCommon::ESensorId::eIcp20100>
{
  static constexpr float skfNoiseStd_{ 0.1F }; // Pa / sqrt(Hz)
  static constexpr float skfMaxBias_{ 50.0F };  // Pa
};

/// Barometer monitor parameters specialization for STMicroelectronics LPS22
template<>
struct SBaroMonitorParameters<NFusionLibCommon::ESensorId::eLps22>
{
  static constexpr float skfNoiseStd_{ 0.34F }; // Pa / sqrt(Hz)
  static constexpr float skfMaxBias_{ 100.0F };  // Pa
};


template<NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
float CBarometerMonitorPolicy<SensorId1, SensorId2, SensorId3>::getScalarSignalByLabelImpl(const NFusionLibCommon::SBarometerData& orSensorData, NBaroMonitorApi::SArrayLabeledByPressureSignal::EnumType eSignalLabel)
{
  using ESignalLabels = NBaroMonitorApi::SArrayLabeledByPressureSignal::EnumType;
  float fValue = 0.0F;

  switch (eSignalLabel)
  {
  case ESignalLabels::ePressure:
    fValue = orSensorData.fPressure_;
    break;
  default:
    assert(false);
    break;
  }

  return fValue;
}

template<NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
float CBarometerMonitorPolicy<SensorId1, SensorId2, SensorId3>::getSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor, NBaroMonitorApi::SArrayLabeledByPressureSignal::EnumType eSignalLabel, const CMeasurement& korMeasurement)
{
  // intentionally unused
  (void)korMeasurement;
  (void)eSignalLabel;

  float fNoiseStd{ 0.0F };
  float fMaxBias{ 0.0F };
  static const float skfSqrtFrequency{ std::sqrt(skfSignalSamplingFreq_) };

  switch (eSensor)
  {
  case skeSensorId1_:
    fNoiseStd = SBaroMonitorParameters<skeSensorId1_>::skfNoiseStd_ * skfSqrtFrequency;
    fMaxBias = SBaroMonitorParameters<skeSensorId1_>::skfMaxBias_;
    break;
  case skeSensorId2_:
    fNoiseStd = SBaroMonitorParameters<skeSensorId2_>::skfNoiseStd_ * skfSqrtFrequency;
    fMaxBias = SBaroMonitorParameters<skeSensorId2_>::skfMaxBias_;
    break;
  case skeSensorId3_:
    fNoiseStd = SBaroMonitorParameters<skeSensorId3_>::skfNoiseStd_ * skfSqrtFrequency;
    fMaxBias = SBaroMonitorParameters<skeSensorId3_>::skfMaxBias_;
    break;
  default:
    assert(false);
    break;
  }

  const float kfStdTotal = fMaxBias * 0.35F + fNoiseStd;

  return kfStdTotal * kfStdTotal;
}

template<NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
CParityMonitor::SParameters CBarometerMonitorPolicy<SensorId1, SensorId2, SensorId3>::getParityMonitorParametersImpl(NBaroMonitorApi::SArrayLabeledByPressureSignal::EnumType eSignalLabel)
{
  (void)eSignalLabel; // single signal

  CParityMonitor::SParameters oParameters;

  oParameters.fDecisionThreshold2_ = 2.25F * 6.63F; ///< 2.25x 0.01 quantile of chi2 with 1 degrees of freedom
  oParameters.fDecisionThreshold3_ = 2.25F * 9.21F; ///< 2.25x 0.01 quantile of chi2 with 2 degrees of freedom
  oParameters.fDecisionThresholdLowpass2_ = 6.63F; ///< 0.01 quantile of chi2 with 1 degrees of freedom
  oParameters.fDecisionThresholdLowpass3_ = 9.21F; ///< 0.01 quantile of chi2 with 2 degrees of freedom
  oParameters.fLowpassFilterCutoffFreq_ = 3.0F;
  oParameters.fSignalSamplingFreq_ = skfSignalSamplingFreq_;

  return oParameters;
}

template<NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
float CBarometerMonitorPolicy<SensorId1, SensorId2, SensorId3>::getFilteredSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor, NBaroMonitorApi::SArrayLabeledByPressureSignal::EnumType eSignalLabel, const CScalarSignals& korFilteredSignals)
{
  // intentionally unused
  (void)korFilteredSignals;
  (void)eSignalLabel;

  float fMaxBias{ 0.0F };

  switch (eSensor)
  {
  case skeSensorId1_:
    fMaxBias = SBaroMonitorParameters<skeSensorId1_>::skfMaxBias_;
    break;
  case skeSensorId2_:
    fMaxBias = SBaroMonitorParameters<skeSensorId2_>::skfMaxBias_;
    break;
  case skeSensorId3_:
    fMaxBias = SBaroMonitorParameters<skeSensorId3_>::skfMaxBias_;
    break;
  default:
    assert(false);
    break;
  }

  const float kfStdTotal = fMaxBias * 0.5F;

  return kfStdTotal * kfStdTotal;
}


#endif // C_BAROMETER_MONITOR_H
