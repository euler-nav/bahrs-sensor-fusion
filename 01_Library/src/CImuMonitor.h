/// @file CImuMonitor.h
/// @brief Declaration of the IMU monitor class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_IMU_MONITOR_H
#define C_IMU_MONITOR_H

#include "TSensorMonitor.h"
#include "TMonitorPolicyBase.h"
#include "ImuMonitorApi.h"
#include "CGeoConstants.h"
#include "CMathConstants.h"

#ifdef _MSC_VER
#include "CCsvWriter.h"
#endif // _MSC_VER

template<NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
class CImuMonitorPolicy : public TMonitorPolicyBase<CImuMonitorPolicy<SensorId1, SensorId2, SensorId3>,
                                                    NFusionLibCommon::SImuMeasurement,
                                                    SensorId1,
                                                    SensorId2,
                                                    SensorId3,
                                                    NImuMonitorApi::SArrayLabeledByImuSignals,
                                                    200U>
{
public:
  using CBaseClass = TMonitorPolicyBase<CImuMonitorPolicy<SensorId1, SensorId2, SensorId3>,
                                                          NFusionLibCommon::SImuMeasurement,
                                                          SensorId1,
                                                          SensorId2,
                                                          SensorId3,
                                                          NImuMonitorApi::SArrayLabeledByImuSignals,
                                                          200U>;

  using typename CBaseClass::EScalarSignalLabels;
  using typename CBaseClass::CMeasurement;
  using typename CBaseClass::CScalarSignals;

  using CBaseClass::skfSignalSamplingFreq_;
  using CBaseClass::skeSensorId1_;
  using CBaseClass::skeSensorId2_;
  using CBaseClass::skeSensorId3_;

private:

  friend CBaseClass;

  static constexpr float skfMaxSpecificForce_{ 3.0F * NNavigationUtilities::CGeoConstants::skfGravity }; ///< Maximum specific force for variance calculation [m/s^2]
  static constexpr float skfMaxAngularRate_{ NNavigationUtilities::CMathConstants::skfTwoPi_ }; ///< Maximum angular rate for variance calculation [rad/s]

  static float getScalarSignalByLabelImpl(const NFusionLibCommon::SImuMeasurement& orSensorData, NImuMonitorApi::SArrayLabeledByImuSignals::EnumType eSignalLabel);

  static CParityMonitor::SParameters getParityMonitorParametersImpl(NImuMonitorApi::SArrayLabeledByImuSignals::EnumType eSignalLabel);

  static float getSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor, EScalarSignalLabels eSignalLabel, const CMeasurement& korMeasurement);

  static float getFilteredSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor, EScalarSignalLabels eSignalLabel, const CScalarSignals& korFilteredSignals);
};

/// Declaration of IMU monitor policy for BAHRS HW V2
using CImuMonitorPolicyBahrsV2 = CImuMonitorPolicy<NFusionLibCommon::ESensorId::eScha63T, NFusionLibCommon::ESensorId::eIcm20789Imu1, NFusionLibCommon::ESensorId::eIcm20789Imu2>;

/// Declaration of IMU monitor policy for BAHRS HW V3
using CImuMonitorPolicyBahrsV3 = CImuMonitorPolicy<NFusionLibCommon::ESensorId::eScha63T, NFusionLibCommon::ESensorId::eBmi270, NFusionLibCommon::ESensorId::eAsm330>;

#ifndef _MSC_VER

using CImuMonitorBahrsV2 = TSensorMonitor<CImuMonitorPolicyBahrsV2>;
using CImuMonitorBahrsV3 = TSensorMonitor<CImuMonitorPolicyBahrsV3>;

#else

template<class ImuMonitorPolicy>
class CImuMonitorBase : public TSensorMonitor<ImuMonitorPolicy>
{
public:
  CImuMonitorBase(const char* kcpDebugFilename) : oDebugWriter_(kcpDebugFilename)
  {
  }

  void WriteDebugOutput()
  {
    oDebugWriter_.Write(this->oTmpMonitorData_, this->oScalarParityMonitors_);
  }

private:
  using CBaseClass = TSensorMonitor<ImuMonitorPolicy>;
  using typename CBaseClass::CDetectionResults;
  using typename CBaseClass::CIsolationResults;
  using typename CBaseClass::EScalarSignals;
  using typename CBaseClass::CFaultySensorIndices;

  class CImuMonitorDebugWriter : public CCsvWriter
  {
  public:
    CImuMonitorDebugWriter() = delete;
    CImuMonitorDebugWriter(const string& korFilename) : CCsvWriter(korFilename, getColumnNames())
    {
    }

    void Write(typename CBaseClass::STmpMonitorData& oTmpMonitorData,
      typename CBaseClass::CParityMonitorArray& orParityMonitorArray)
    {
      const auto koSignalLabels{ NImuMonitorApi::SArrayLabeledByImuSignals::GetSensorLabels() };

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

  protected:

  private:
    static vector<string> getColumnNames()
    {
      return vector<string>{
        "Detection Status Specific Force X",
        "Detection Status Specific Force Y",
        "Detection Status Specific Force Z",
        "Detection Status Angular Rate X",
        "Detection Status Angular Rate Y",
        "Detection Status Angular Rate Z",

        "Isolation Status Specific Force X",
        "Isolation Status Specific Force Y",
        "Isolation Status Specific Force Z",
        "Isolation Status Angular Rate X",
        "Isolation Status Angular Rate Y",
        "Isolation Status Angular Rate Z",

        "Decision Variable Specific Force X",
        "Decision Variable Specific Force Y",
        "Decision Variable Specific Force Z",
        "Decision Variable Angular Rate X",
        "Decision Variable Angular Rate Y",
        "Decision Variable Angular Rate Z",

        "Decision Variable Lowpass Specific Force X",
        "Decision Variable Lowpass Specific Force Y",
        "Decision Variable Lowpass Specific Force Z",
        "Decision Variable Lowpass Angular Rate X",
        "Decision Variable Lowpass Angular Rate Y",
        "Decision Variable Lowpass Angular Rate Z",

        "Isolated Sensor Specific Force X",
        "Isolated Sensor Specific Force Y",
        "Isolated Sensor Specific Force Z",
        "Isolated Sensor Angular Rate X",
        "Isolated Sensor Angular Rate Y",
        "Isolated Sensor Angular Rate Z" };
    }
  };

  CImuMonitorDebugWriter oDebugWriter_;
};


using CImuMonitorBahrsV2 = CImuMonitorBase<CImuMonitorPolicyBahrsV2>;
using CImuMonitorBahrsV3 = CImuMonitorBase<CImuMonitorPolicyBahrsV3>;

#endif // _MSC_VER

/// IMU monitor parameters
template<NFusionLibCommon::ESensorId ImuId> struct SImuMonitorParameters;

/// IMU monitor parameters specialization for Murata SCHA63T
template<>
struct SImuMonitorParameters<NFusionLibCommon::ESensorId::eScha63T>
{
  static constexpr float skfMaxSpecificForceBias_{ 0.12F };
  static constexpr float skfMaxSpecificForceScaleError_{ 0.002F };
  static constexpr float skfVelocityRandomWalk_{ 0.0035F };
  static constexpr float skfMaxAccelAlignmentError_{ 0.0026F };

  static constexpr float skfMaxAngularRateBias_{ 0.0035F };
  static constexpr float skfMaxAngularRateScaleError_{ 0.006F };
  static constexpr float skfAngleRandomWalk_{ 0.000032F };
  static constexpr float skfMaxGyroAlignmentError_{ 0.0087F };
};

/// IMU monitor parameters specialization for TDK ICM-20789 (the first chip instance)
template<>
struct SImuMonitorParameters<NFusionLibCommon::ESensorId::eIcm20789Imu1>
{
  static constexpr float skfMaxSpecificForceBias_{ 0.5F };
  static constexpr float skfMaxSpecificForceScaleError_{ 0.03F };
  static constexpr float skfVelocityRandomWalk_{ 0.0707F }; // Tuned for extreme vibrations on small multicopter platforms
  static constexpr float skfMaxAccelAlignmentError_{ 0.02F };

  static constexpr float skfMaxAngularRateBias_{ 0.02F };
  static constexpr float skfMaxAngularRateScaleError_{ 0.03F };
  static constexpr float skfAngleRandomWalk_{ 0.0003F };
  static constexpr float skfMaxGyroAlignmentError_{ 0.02F };
};

/// IMU monitor parameters specialization for TDK ICM-20789 (the second chip instance)
template<>
struct SImuMonitorParameters<NFusionLibCommon::ESensorId::eIcm20789Imu2>
{
  static constexpr float skfMaxSpecificForceBias_{ 0.5F };
  static constexpr float skfMaxSpecificForceScaleError_{ 0.03F };
  static constexpr float skfVelocityRandomWalk_{ 0.0707F }; // Tuned for extreme vibrations on small multicopter platforms
  static constexpr float skfMaxAccelAlignmentError_{ 0.02F };

  static constexpr float skfMaxAngularRateBias_{ 0.02F };
  static constexpr float skfMaxAngularRateScaleError_{ 0.03F };
  static constexpr float skfAngleRandomWalk_{ 0.0003F };
  static constexpr float skfMaxGyroAlignmentError_{ 0.02F };
};

/// IMU monitor parameters specialization for Bosch BMI270
template<>
struct SImuMonitorParameters<NFusionLibCommon::ESensorId::eBmi270>
{
  static constexpr float skfMaxSpecificForceBias_{ 0.2F };
  static constexpr float skfMaxSpecificForceScaleError_{ 0.005F };
  static constexpr float skfVelocityRandomWalk_{ 0.0118F }; // Tuned for extreme vibrations on small multicopter platforms
  static constexpr float skfMaxAccelAlignmentError_{ 0.017453F };

  static constexpr float skfMaxAngularRateBias_{ 0.01F };
  static constexpr float skfMaxAngularRateScaleError_{ 0.02F };
  static constexpr float skfAngleRandomWalk_{ 0.0003665F };
  static constexpr float skfMaxGyroAlignmentError_{ 0.017453F };
};

/// IMU monitor parameters specialization for STMicroelectronics ASM330
template<>
struct SImuMonitorParameters<NFusionLibCommon::ESensorId::eAsm330>
{
  static constexpr float skfMaxSpecificForceBias_{ 0.3F };
  static constexpr float skfMaxSpecificForceScaleError_{ 0.02F };
  static constexpr float skfVelocityRandomWalk_{ 0.0082F }; // Tuned for extreme vibrations on small multicopter platforms
  static constexpr float skfMaxAccelAlignmentError_{ 0.017453F };

  static constexpr float skfMaxAngularRateBias_{ 0.02F };
  static constexpr float skfMaxAngularRateScaleError_{ 0.02F };
  static constexpr float skfAngleRandomWalk_{ 0.0000611F };
  static constexpr float skfMaxGyroAlignmentError_{ 0.017453F };
};

template<NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
float CImuMonitorPolicy<SensorId1, SensorId2, SensorId3>::getScalarSignalByLabelImpl(const NFusionLibCommon::SImuMeasurement& orSensorData, NImuMonitorApi::SArrayLabeledByImuSignals::EnumType eSignalLabel)
{
  using ESignalLabels = NImuMonitorApi::SArrayLabeledByImuSignals::EnumType;
  float fValue = 0.0F;

  switch (eSignalLabel)
  {
  case ESignalLabels::eSpecificForceX:
    fValue = orSensorData.fSpecificForceX_;
    break;
  case ESignalLabels::eSpecificForceY:
    fValue = orSensorData.fSpecificForceY_;
    break;
  case ESignalLabels::eSpecificForceZ:
    fValue = orSensorData.fSpecificForceZ_;
    break;
  case ESignalLabels::eAngularRateX:
    fValue = orSensorData.fAngularRateX_;
    break;
  case ESignalLabels::eAngularRateY:
    fValue = orSensorData.fAngularRateY_;
    break;
  case ESignalLabels::eAngularRateZ:
    fValue = orSensorData.fAngularRateZ_;
    break;
  default:
    assert(false);
    break;
  }

  return fValue;
}

template<NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
float CImuMonitorPolicy<SensorId1, SensorId2, SensorId3>::getSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor, EScalarSignalLabels eSignalLabel, const CMeasurement& korMeasurement)
{
  (void)korMeasurement; // Intentionally unused

  static const float skfSqrtFrequency{ std::sqrt(skfSignalSamplingFreq_) };
  float fMaxBias{ 0.0F };
  float fMaxScaleError{ 0.0F };
  float fMaxAlignmentError{ 0.0F };
  float fNoiseStd{ 0.0F };
  float fMaxSignal{ 0.0F };

  using ESignalLabels = NImuMonitorApi::SArrayLabeledByImuSignals::EnumType;
  using NFusionLibCommon::ESensorId;

  switch (eSignalLabel)
  {
  case ESignalLabels::eSpecificForceX:
    // Fall through
  case ESignalLabels::eSpecificForceY:
    // Fall through
  case ESignalLabels::eSpecificForceZ:
    // Tuned for extreme vibrations on small multicopter platforms
    switch (eSensor)
    {
    case skeSensorId1_:
      fNoiseStd = SImuMonitorParameters<skeSensorId1_>::skfVelocityRandomWalk_ * skfSqrtFrequency;
      fMaxBias = SImuMonitorParameters<skeSensorId1_>::skfMaxSpecificForceBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId1_>::skfMaxSpecificForceScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId1_>::skfMaxAccelAlignmentError_;
      break;
    case skeSensorId2_:
      fNoiseStd = SImuMonitorParameters<skeSensorId2_>::skfVelocityRandomWalk_ * skfSqrtFrequency;
      fMaxBias = SImuMonitorParameters<skeSensorId2_>::skfMaxSpecificForceBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId2_>::skfMaxSpecificForceScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId2_>::skfMaxAccelAlignmentError_;
      break;
    case skeSensorId3_:
      fNoiseStd = SImuMonitorParameters<skeSensorId3_>::skfVelocityRandomWalk_ * skfSqrtFrequency;
      fMaxBias = SImuMonitorParameters<skeSensorId3_>::skfMaxSpecificForceBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId3_>::skfMaxSpecificForceScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId3_>::skfMaxAccelAlignmentError_;
      break;
    default:
      assert(false);
      break;
    }
    fMaxSignal = skfMaxSpecificForce_;
    break;
  case ESignalLabels::eAngularRateX:
    // Fall through
  case ESignalLabels::eAngularRateY:
    // Fall through
  case ESignalLabels::eAngularRateZ:
    switch (eSensor)
    {
    case skeSensorId1_:
      fNoiseStd = SImuMonitorParameters<skeSensorId1_>::skfAngleRandomWalk_ * skfSqrtFrequency;
      fMaxBias = SImuMonitorParameters<skeSensorId1_>::skfMaxAngularRateBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId1_>::skfMaxAngularRateScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId1_>::skfMaxGyroAlignmentError_;
      break;
    case skeSensorId2_:
      fNoiseStd = SImuMonitorParameters<skeSensorId2_>::skfAngleRandomWalk_ * skfSqrtFrequency;
      fMaxBias = SImuMonitorParameters<skeSensorId2_>::skfMaxAngularRateBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId2_>::skfMaxAngularRateScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId2_>::skfMaxGyroAlignmentError_;
      break;
    case skeSensorId3_:
      fNoiseStd = SImuMonitorParameters<skeSensorId3_>::skfAngleRandomWalk_ * skfSqrtFrequency;
      fMaxBias = SImuMonitorParameters<skeSensorId3_>::skfMaxAngularRateBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId3_>::skfMaxAngularRateScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId3_>::skfMaxGyroAlignmentError_;
      break;
    default:
      assert(false);
      break;
    }
    fMaxSignal = skfMaxAngularRate_;
    break;
  default:
    assert(false);
    break;
  }

  const float kfStdTotal = (fMaxBias + (fMaxScaleError + 2.0F * fMaxAlignmentError) * std::abs(fMaxSignal)) * 0.35F + fNoiseStd;

  return kfStdTotal * kfStdTotal;
}

template<NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
float CImuMonitorPolicy<SensorId1, SensorId2, SensorId3>::getFilteredSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor, EScalarSignalLabels eSignalLabel, const CScalarSignals& korFilteredSignals)
{
  float fMaxBias{ 0.0F };
  float fMaxScaleError{ 0.0F };
  float fMaxAlignmentError{ 0.0F };
  float fSignal{ 0.0F };
  float fSignalAxis2{ 0.0F };
  float fSignalAxis3{ 0.0F };
  float fMaxSignal{ 0.0F };
  float fBiasLikeStdFactor{ 1.0F };

  using ESignalLabels = NImuMonitorApi::SArrayLabeledByImuSignals::EnumType;
  using NFusionLibCommon::ESensorId;

  switch (eSignalLabel)
  {
  case ESignalLabels::eSpecificForceX:
    // Fall through
  case ESignalLabels::eSpecificForceY:
    // Fall through
  case ESignalLabels::eSpecificForceZ:
    // Tuned for extreme vibrations on small multicopter platforms
    switch (eSensor)
    {
    case skeSensorId1_:
      fMaxBias = SImuMonitorParameters<skeSensorId1_>::skfMaxSpecificForceBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId1_>::skfMaxSpecificForceScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId1_>::skfMaxAccelAlignmentError_;
      break;
    case skeSensorId2_:
      fMaxBias = SImuMonitorParameters<skeSensorId2_>::skfMaxSpecificForceBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId2_>::skfMaxSpecificForceScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId2_>::skfMaxAccelAlignmentError_;
      break;
    case skeSensorId3_:
      fMaxBias = SImuMonitorParameters<skeSensorId3_>::skfMaxSpecificForceBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId3_>::skfMaxSpecificForceScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId3_>::skfMaxAccelAlignmentError_;
      break;
    default:
      assert(false);
      break;
    }
    fBiasLikeStdFactor = 0.75F;
    fMaxSignal = skfMaxSpecificForce_;
    break;
  case ESignalLabels::eAngularRateX:
    // Fall through
  case ESignalLabels::eAngularRateY:
    // Fall through
  case ESignalLabels::eAngularRateZ:
    switch (eSensor)
    {
    case skeSensorId1_:
      fMaxBias = SImuMonitorParameters<skeSensorId1_>::skfMaxAngularRateBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId1_>::skfMaxAngularRateScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId1_>::skfMaxGyroAlignmentError_;
      break;
    case skeSensorId2_:
      fMaxBias = SImuMonitorParameters<skeSensorId2_>::skfMaxAngularRateBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId2_>::skfMaxAngularRateScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId2_>::skfMaxGyroAlignmentError_;
      break;
    case skeSensorId3_:
      fMaxBias = SImuMonitorParameters<skeSensorId3_>::skfMaxAngularRateBias_;
      fMaxScaleError = SImuMonitorParameters<skeSensorId3_>::skfMaxAngularRateScaleError_;
      fMaxAlignmentError = SImuMonitorParameters<skeSensorId3_>::skfMaxGyroAlignmentError_;
      break;
    default:
      assert(false);
      break;
    }
    fBiasLikeStdFactor = 0.75F;
    fMaxSignal = skfMaxAngularRate_;
    break;
  default:
    assert(false);
    break;
  }

  switch (eSignalLabel)
  {
  case ESignalLabels::eSpecificForceX:
    fSignal = korFilteredSignals[EScalarSignalLabels::eSpecificForceX];
    fSignalAxis2 = korFilteredSignals[EScalarSignalLabels::eSpecificForceY];
    fSignalAxis3 = korFilteredSignals[EScalarSignalLabels::eSpecificForceZ];
    break;
  case ESignalLabels::eSpecificForceY:
    fSignal = korFilteredSignals[EScalarSignalLabels::eSpecificForceY];
    fSignalAxis2 = korFilteredSignals[EScalarSignalLabels::eSpecificForceX];
    fSignalAxis3 = korFilteredSignals[EScalarSignalLabels::eSpecificForceZ];
    break;
  case ESignalLabels::eSpecificForceZ:
    fSignal = korFilteredSignals[EScalarSignalLabels::eSpecificForceZ];
    fSignalAxis2 = korFilteredSignals[EScalarSignalLabels::eSpecificForceX];
    fSignalAxis3 = korFilteredSignals[EScalarSignalLabels::eSpecificForceY];
    break;
  case ESignalLabels::eAngularRateX:
    fSignal = korFilteredSignals[EScalarSignalLabels::eAngularRateX];
    fSignalAxis2 = korFilteredSignals[EScalarSignalLabels::eAngularRateY];
    fSignalAxis3 = korFilteredSignals[EScalarSignalLabels::eAngularRateZ];
    break;
  case ESignalLabels::eAngularRateY:
    fSignal = korFilteredSignals[EScalarSignalLabels::eAngularRateY];
    fSignalAxis2 = korFilteredSignals[EScalarSignalLabels::eAngularRateX];
    fSignalAxis3 = korFilteredSignals[EScalarSignalLabels::eAngularRateZ];
    break;
  case ESignalLabels::eAngularRateZ:
    fSignal = korFilteredSignals[EScalarSignalLabels::eAngularRateZ];
    fSignalAxis2 = korFilteredSignals[EScalarSignalLabels::eAngularRateX];
    fSignalAxis3 = korFilteredSignals[EScalarSignalLabels::eAngularRateY];
    break;
  default:
    assert(false);
    break;
  }

  const float kfStdTotal = (fMaxBias + fMaxScaleError * std::min(std::abs(fSignal), fMaxSignal) +
    fMaxAlignmentError * (std::min(std::abs(fSignalAxis2), fMaxSignal) + std::min(std::abs(fSignalAxis3), fMaxSignal))) * fBiasLikeStdFactor;

  return kfStdTotal * kfStdTotal;
}

template<NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
CParityMonitor::SParameters CImuMonitorPolicy<SensorId1, SensorId2, SensorId3>::getParityMonitorParametersImpl(NImuMonitorApi::SArrayLabeledByImuSignals::EnumType eSignalLabel)
{
  CParityMonitor::SParameters oParameters;

  using ESignalLabels = NImuMonitorApi::SArrayLabeledByImuSignals::EnumType;

  switch (eSignalLabel)
  {
  case ESignalLabels::eSpecificForceX:
    // Fall through
  case ESignalLabels::eSpecificForceY:
    // Fall through
  case ESignalLabels::eSpecificForceZ:
    oParameters.fDecisionThreshold2_ = 6.63F; ///< 2.25x 0.01 quantile of chi2 with 1 degrees of freedom
    oParameters.fDecisionThreshold3_ = 9.21F; ///< 2.25x 0.01 quantile of chi2 with 2 degrees of freedom
    oParameters.fDecisionThresholdLowpass2_ = 6.63F; ///< 0.01 quantile of chi2 with 1 degrees of freedom
    oParameters.fDecisionThresholdLowpass3_ = 5.99F; ///< 0.01 quantile of chi2 with 2 degrees of freedom
    oParameters.fLowpassFilterCutoffFreq_ = 3.0F;
    oParameters.fSignalSamplingFreq_ = skfSignalSamplingFreq_;
    break;
  case ESignalLabels::eAngularRateX:
    // Fall through
  case ESignalLabels::eAngularRateY:
    // Fall through
  case ESignalLabels::eAngularRateZ:
    oParameters.fDecisionThreshold2_ = 6.63F; ///< 2.25x 0.01 quantile of chi2 with 1 degrees of freedom
    oParameters.fDecisionThreshold3_ = 9.21F; ///< 2.25x 0.01 quantile of chi2 with 2 degrees of freedom
    oParameters.fDecisionThresholdLowpass2_ = 6.63F; ///< 0.01 quantile of chi2 with 1 degrees of freedom
    oParameters.fDecisionThresholdLowpass3_ = 5.99F; ///< 0.01 quantile of chi2 with 2 degrees of freedom
    oParameters.fLowpassFilterCutoffFreq_ = 3.0F;
    oParameters.fSignalSamplingFreq_ = skfSignalSamplingFreq_;
    break;
  default:
    break;
  }
  return oParameters;
}

#endif // C_IMU_MONITOR_H
