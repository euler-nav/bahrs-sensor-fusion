/// @file CBahrsFilter.cpp
/// @brief Implementation of the BAHRS filter.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CBahrsFilter.h"
#include "NavigationUtilities.h"
#include "CMathConstants.h"

using namespace NBahrsFilterApi;

const CBlockMatrixMap CBahrsFilter::skoSystemMatrixBlockMap_({ 0, 1, 2, 4, 7, 10, 13, 16 },
                                                             { 0, 1, 2, 4, 7, 10, 13, 16 },
                                                             { { true, false, true, true, true, true, true, true },
                                                               { false, true, false, false, true, false, true, true },
                                                               { true, true, true, true, false, true, false, true },
                                                               { true, true, true, false, true, true, true, true },
                                                               { true, true, true, true, false, true, true, true },
                                                               { true, true, true, true, true, false, true, true },
                                                               { true, true, true, true, true, true, false, true },
                                                               { true, true, true, true, true, true, true, false } });

const CBlockMatrixMap CBahrsFilter::skoTransposedSystemMatrixBlockMap_({ 0, 1, 2, 4, 7, 10, 13, 16 },
                                                                       { 0, 1, 2, 4, 7, 10, 13, 16 },
                                                                       { { true, false, true, true, true, true, true, true },
                                                                         { false, true, true, true, true, true, true, true },
                                                                         { true, false, true, true, true, true, true, true },
                                                                         { true, false, true, false, true, true, true, true },
                                                                         { true, true, false, true, false, true, true, true },
                                                                         { true, false, true, true, true, false, true, true },
                                                                         { true, true, false, true, true, true, false, true },
                                                                         { true, true, true, true, true, true, true, false } });

CBahrsFilter::CBahrsFilter(NFusionLibCommon::ESensorId eImuId, NFusionLibCommon::ESensorId ePressureSensorId) :
  keImuId_(eImuId),
  kePressureSensorId_(ePressureSensorId),
  koConfig_(CBahrsFilter::SConfig()),
  oFilteredSpecificForceX_(koConfig_.fLowassCutoffFreq_, 2.0F / koConfig_.fNominalDeltaTime_),
  oFilteredSpecificForceY_(koConfig_.fLowassCutoffFreq_, 2.0F / koConfig_.fNominalDeltaTime_),
  oFilteredSpecificForceZ_(koConfig_.fLowassCutoffFreq_, 2.0F / koConfig_.fNominalDeltaTime_)
{
}

void CBahrsFilter::SetInput(const NFusionLibCommon::SImuMeasurement& korImuData)
{
  if (korImuData.bValid_ && (keImuId_ == korImuData.eSensorId_))
  {
    SImuData oImuData;

    oImuData.uTimestampUs_ = korImuData.uTimestampUs_;
    oImuData.oSpecificForce_(0) = korImuData.fSpecificForceX_;
    oImuData.oSpecificForce_(1) = korImuData.fSpecificForceY_;
    oImuData.oSpecificForce_(2) = korImuData.fSpecificForceZ_;
    oImuData.oAngularRate_(0) = korImuData.fAngularRateX_;
    oImuData.oAngularRate_(1) = korImuData.fAngularRateY_;
    oImuData.oAngularRate_(2) = korImuData.fAngularRateZ_;

    oImuBufferTmp_.Add(oImuData);
    oFilteredSpecificForceX_.Add(oImuData.oSpecificForce_(0));
    oFilteredSpecificForceY_.Add(oImuData.oSpecificForce_(1));
    oFilteredSpecificForceZ_.Add(oImuData.oSpecificForce_(2));
  }
}

void CBahrsFilter::SetInput(const NFusionLibCommon::SBarometerData& korPressureData)
{
  if (korPressureData.bValid_ && (kePressureSensorId_ == korPressureData.eSensorId_))
  {
    oPressureBufferTmp_.Add(korPressureData);
  }
}

SOutputData CBahrsFilter::GetOutput()
{
  return oOutput_;
}

void CBahrsFilter::PrepareInputs()
{
  oImuBuffer_ = oImuBufferTmp_;
  oPressureBuffer_ = oPressureBufferTmp_;
  oFilteredSpecificForce_ = Eigen::Vector3f(oFilteredSpecificForceX_.Get(),
                                            oFilteredSpecificForceY_.Get(),
                                            oFilteredSpecificForceZ_.Get());
}

void CBahrsFilter::selectMode()
{
  // At first we check for timing issues.
  if (EFilterModes::RUNNING == eFilterMode_)
  {
    if ((uTimeOfCallUs_ < uFilterTimeUs_) || (uTimeOfCallUs_ < oImuBuffer_(2).uTimestampUs_))
    {
      // This case is weird, we should reset.
      Reset();
    }
    else if ((oImuBuffer_(1).uTimestampUs_ < oImuBuffer_(0).uTimestampUs_) ||
             (oImuBuffer_(1).uTimestampUs_ > oImuBuffer_(2).uTimestampUs_))
    {
      // Check timestamps of the inertial measurements in the buffer.
      // The timestamps are not increasing, so we reset.
      Reset();
    }
    else if ((1e-6F * static_cast<float>(uTimeOfCallUs_ - oImuBuffer_(2).uTimestampUs_)) > koConfig_.fMaxExtrapolationTime_)
    {
      // We are extrapolating for too long.
      Reset();
    }
    else
    {
      // operate normally
    }
  }
}

void CBahrsFilter::init()
{
  if ((oImuBuffer_.Capacity() == oImuBuffer_.Size()) &&
      (oPressureBuffer_.Size() == oPressureBuffer_.Capacity()))
  {
    bool bStatus = initializeState();

    if (true == bStatus)
    {
      bStatus = initializeCovariance();
    }

    if (true == bStatus)
    {
      uFilterTimeUs_ = oImuBuffer_(skiImuBufferCapacity_ - 1).uTimestampUs_;
      eFilterMode_ = EFilterModes::RUNNING;
    }
  }
}

void CBahrsFilter::predictState()
{
  CImuBuffer3_t oImuDataForRungeKutta;
  oEpochAuxData_.fEpochDeltaTime_ = 0.0F;
  oEpochAuxData_.bIsExtrapolating_ = false;

  if (uFilterTimeUs_ == oImuBuffer_(0).uTimestampUs_)
  {
    // We have received 2 new meaasurements since the latest epoch.
    // This is the nominal mode, so we can use the current buffer
    // as a direct input to the Runge-Kutta integrator.

    oEpochAuxData_.fEpochDeltaTime_ = 1e-6F * static_cast<float>(oImuBuffer_(2).uTimestampUs_ - uFilterTimeUs_);

    for (int iMeasurementIndex = 0; iMeasurementIndex < 3; ++iMeasurementIndex)
    {
      oImuDataForRungeKutta.Add(oImuBuffer_(iMeasurementIndex));
    }

    uFilterTimeUs_ = oImuBuffer_(2).uTimestampUs_;
  }
  else if (uFilterTimeUs_ == oImuBuffer_(1).uTimestampUs_)
  {
    // We have received just 1 new measurement since the latest epoch.
    // This is not good, but we will not give up. However, we should
    // report an error if this keeps on happening.

    oEpochAuxData_.fEpochDeltaTime_ = (1e-6F) * static_cast<float>(oImuBuffer_(2).uTimestampUs_ - oImuBuffer_(1).uTimestampUs_);

    oImuDataForRungeKutta.Add(oImuBuffer_(1));

    SImuData oImuData;
    oImuData.oAngularRate_ = 0.5F * (oImuBuffer_(1).oAngularRate_ + oImuBuffer_(2).oAngularRate_);
    oImuData.oSpecificForce_ = 0.5F * (oImuBuffer_(1).oSpecificForce_ + oImuBuffer_(2).oSpecificForce_);
    oImuData.uTimestampUs_ = oImuBuffer_(1).uTimestampUs_ + static_cast<uint32_t>((1e6F * 0.5F) * oEpochAuxData_.fEpochDeltaTime_);

    oImuDataForRungeKutta.Add(oImuData);
    oImuDataForRungeKutta.Add(oImuBuffer_(2));

    uFilterTimeUs_ = oImuBuffer_(2).uTimestampUs_;
  }
  else if (uFilterTimeUs_ >= oImuBuffer_(2).uTimestampUs_)
  {
    // IMU data loss. We shall extrapolate.
    oImuDataForRungeKutta.Add(oImuBuffer_(2));
    oImuDataForRungeKutta.Add(oImuBuffer_(2));
    oImuDataForRungeKutta.Add(oImuBuffer_(2));
    oEpochAuxData_.fEpochDeltaTime_ = 1e-6F * static_cast<float>(uTimeOfCallUs_ - uFilterTimeUs_);
    uFilterTimeUs_ = uTimeOfCallUs_;
    oEpochAuxData_.bIsExtrapolating_ = true;
  }
  else if (uFilterTimeUs_ < oImuBuffer_(2).uTimestampUs_)
  {
    // Transition from data loss to normal operation.
    oImuDataForRungeKutta.Add(oImuBuffer_(2));
    oImuDataForRungeKutta.Add(oImuBuffer_(2));
    oImuDataForRungeKutta.Add(oImuBuffer_(2));
    oEpochAuxData_.fEpochDeltaTime_ = 1e-6F * static_cast<float>(oImuBuffer_(2).uTimestampUs_ - uFilterTimeUs_);
    uFilterTimeUs_ = oImuBuffer_(2).uTimestampUs_;
  }
  else
  {
    assert(false);
  }

  for (int iIndex = 0; iIndex < 3; ++iIndex)
  {
    const Eigen::Vector3f koSpecificForceTmp{
      oStateVector_.oAccelerometerScaleFactor_(eAxisX) * oImuDataForRungeKutta(iIndex).oSpecificForce_(eAxisX),
      oStateVector_.oAccelerometerScaleFactor_(eAxisY) * oImuDataForRungeKutta(iIndex).oSpecificForce_(eAxisY),
      oStateVector_.oAccelerometerScaleFactor_(eAxisZ) * oImuDataForRungeKutta(iIndex).oSpecificForce_(eAxisZ) };

    const Eigen::Vector3f koAngularRateTmp{
      oStateVector_.oGyroscopeScaleFactor_(eAxisX) * oImuDataForRungeKutta(iIndex).oAngularRate_(eAxisX),
      oStateVector_.oGyroscopeScaleFactor_(eAxisY) * oImuDataForRungeKutta(iIndex).oAngularRate_(eAxisY),
      oStateVector_.oGyroscopeScaleFactor_(eAxisZ) * oImuDataForRungeKutta(iIndex).oAngularRate_(eAxisZ) };

    oImuDataForRungeKutta(iIndex).oSpecificForce_ = koSpecificForceTmp + oStateVector_.oAccelerometerBias_;
    oImuDataForRungeKutta(iIndex).oAngularRate_ = koAngularRateTmp + oStateVector_.oGyroscopeBias_;
  }

  const SCorrelationTime& korMarkovProcessConstants = CKfTuningParamsDatabase::GetParams(keImuId_).oMarkovProcessConstants_;

  oStateVector_ = predictStateRk4(oImuDataForRungeKutta, oEpochAuxData_.fEpochDeltaTime_, korMarkovProcessConstants, oStateVector_);

  if (true == oPersistentAuxData_.bHeightDiverged_)
  {
    // We do not estimate height and vertical velocity if divergence was detected.
    oStateVector_.fHeight_ = 0.0F;
    oStateVector_.fVelocityDown_ = 0.0F;
  }

  // Save some helpful auxiliary information that will be needed later
  const auto oMeanSpecificForce = (1.0F / 3.0F) * (oImuDataForRungeKutta(0).oSpecificForce_ + oImuDataForRungeKutta(1).oSpecificForce_ + oImuDataForRungeKutta(2).oSpecificForce_);
  oEpochAuxData_.oMeanCompensatedSpecificForce_ = oMeanSpecificForce;
  oEpochAuxData_.oLatestCompensatedSpecificForce_ = oImuDataForRungeKutta(2).oSpecificForce_;
  oEpochAuxData_.oAngularRateComp_ = oImuDataForRungeKutta(2).oAngularRate_;
  oEpochAuxData_.oCnb_ = NNavigationUtilities::DcmFromQuaternion(oStateVector_.oQuaternionBodyToNed_);

  oEpochAuxData_.fIndicator1 = oImuBuffer_(2).oSpecificForce_.norm() - skfGravity_;
  oEpochAuxData_.fIndicator2 = oFilteredSpecificForce_.norm() - skfGravity_;

  const Eigen::Vector3f oFilteredCompensatedSpecificForce_{
    oStateVector_.oAccelerometerScaleFactor_(eAxisX) * oFilteredSpecificForce_(eAxisX) + oStateVector_.oAccelerometerBias_(eAxisX),
    oStateVector_.oAccelerometerScaleFactor_(eAxisY) * oFilteredSpecificForce_(eAxisY) + oStateVector_.oAccelerometerBias_(eAxisY),
    oStateVector_.oAccelerometerScaleFactor_(eAxisZ) * oFilteredSpecificForce_(eAxisZ) + oStateVector_.oAccelerometerBias_(eAxisZ)
  };

  const Eigen::Vector3f koFilteredSpecificForceN = oEpochAuxData_.oCnb_ * oFilteredCompensatedSpecificForce_;
  const float kfAccelDownFiltered = koFilteredSpecificForceN(2) + skfGravity_;

  // The following computation relates deviation of the specific force magnitude from gravity
  // with horizontal and vertical acceleration components. With a_n = f_n + g_n, g_n = (0, 0, g):
  // 
  // ||f_n|| - g = ||a_n - g_n|| - g = -a_d + 1 / (2 g) * (a_n^2 + a_e^2) + h.o.t.
  // 
  // We remove the influence of the vertical component by adding a_d and use the remaining horizontal
  // acceleration term (scaled by g) as measurement variance.

  const float kfVar = std::fabs(oEpochAuxData_.fIndicator2 + kfAccelDownFiltered) * skfGravity_;

  oEpochAuxData_.fSpecificForceVariance_ = kfVar;
}

void CBahrsFilter::prepareOutput()
{
  oOutput_ = SOutputData();

  oOutput_.eFilterMode_ = eFilterMode_;

  if ((EFilterModes::RUNNING == eFilterMode_) || (EFilterModes::IDLE == eFilterMode_))
  {
    oOutput_.oState_ = oStateVector_;
    oOutput_.uTimestampUs_ = uFilterTimeUs_;
    oOutput_.bVerticalChannelDiverged_ = oPersistentAuxData_.bHeightDiverged_;
    
    SBahrsStateStd& orOutputStd = oOutput_.oStateStd_;

    int iStateIndex = CErrorStateMap::StartIndex(EErrorStates::eHeight_);
    orOutputStd.fHeight_ = std::sqrt(oCovariance_(iStateIndex, iStateIndex));

    iStateIndex = CErrorStateMap::StartIndex(EErrorStates::eVelocityDown_);
    orOutputStd.fVelocityDown_ = std::sqrt(oCovariance_(iStateIndex, iStateIndex));

    const int kiAttitudeStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAttitude_);

    orOutputStd.oAttitude_(0) = std::sqrt(oCovariance_(kiAttitudeStartIndex, kiAttitudeStartIndex));
    orOutputStd.oAttitude_(1) = std::sqrt(oCovariance_(kiAttitudeStartIndex + 1, kiAttitudeStartIndex + 1));
    orOutputStd.oAttitude_(2) = NNavigationUtilities::CMathConstants::skfPi_ * 0.333333F;

    const int kiAccelBiasStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelBias_);
    const int kiGyroBiasStartIndex = CErrorStateMap::StartIndex(EErrorStates::eGyroBias_);
    const int kiAccelScaleFactorStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelScaleFactor_);
    const int kiGyroScaleFactorStartIndex = CErrorStateMap::StartIndex(EErrorStates::eGyroScaleFactor_);
    const int kiAccelerationNedStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelerationNed_);

    for (int iIndex = 0; iIndex < 3; ++iIndex)
    {
      iStateIndex = kiAccelBiasStartIndex + iIndex;
      orOutputStd.oAccelerometerBias_(iIndex) = std::sqrt(oCovariance_(iStateIndex, iStateIndex));

      iStateIndex = kiGyroBiasStartIndex + iIndex;
      orOutputStd.oGyroscopeBias_(iIndex) = std::sqrt(oCovariance_(iStateIndex, iStateIndex));

      iStateIndex = kiAccelScaleFactorStartIndex + iIndex;
      orOutputStd.oAccelerometerScaleFactor_(iIndex) = std::sqrt(oCovariance_(iStateIndex, iStateIndex));

      iStateIndex = kiGyroScaleFactorStartIndex + iIndex;
      orOutputStd.oGyroscopeScaleFactor_(iIndex) = std::sqrt(oCovariance_(iStateIndex, iStateIndex));

      iStateIndex = kiAccelerationNedStartIndex + iIndex;
      orOutputStd.oAccelerationNed_(iIndex) = std::sqrt(oCovariance_(iStateIndex, iStateIndex));
    }
  }
}

void CBahrsFilter::CompleteEpoch()
{
  oEpochAuxData_ = SEpochAuxiliaryData();

  if (true == bRequestSharedDataReset_)
  {
    oImuBufferTmp_.Clear();
    oPressureBufferTmp_.Clear();
    oFilteredSpecificForceX_.Reset();
    oFilteredSpecificForceY_.Reset();
    oFilteredSpecificForceZ_.Reset();
    bRequestSharedDataReset_ = false;
  }
}

void CBahrsFilter::Reset()
{
  eFilterMode_ = EFilterModes::INIT;
  oImuBuffer_.Clear();
  oPressureBuffer_.Clear();
  oFilteredSpecificForce_.setZero();
  uFilterTimeUs_ = 0U;
  oPersistentAuxData_ = SPersistentAuxiliaryData();
}

void CBahrsFilter::noiseCovarianceMatrix(CCovarianceMatrix_t& orNoiseCovarianceMatrix)
{
  const Eigen::Matrix3f& korCnb = oEpochAuxData_.oCnb_;
  const SInputNoiseVariances& korNoiseVar = CKfTuningParamsDatabase::GetParams(keImuId_).oNoiseVar_;

  orNoiseCovarianceMatrix.setZero();

  // Set Velocity error block
  int iStateIndex = CErrorStateMap::StartIndex(EErrorStates::eVelocityDown_);

  for (int iCol = 0; iCol < 3; ++iCol)
  {
    orNoiseCovarianceMatrix(iStateIndex, iStateIndex) += \
      (korCnb(2, iCol) * korCnb(2, iCol) * korNoiseVar.oAccelNoiseVar_(iCol)) * oEpochAuxData_.fEpochDeltaTime_;
  }

  if (true == oPersistentAuxData_.bHeightDiverged_)
  {
    orNoiseCovarianceMatrix(iStateIndex, iStateIndex) = 0.0F;
  }

  // Set orientation error block
  Eigen::Matrix3f oLambdaGyro;

  oLambdaGyro.setZero();
  oLambdaGyro.diagonal() = korNoiseVar.oGyroNoiseVar_;

  iStateIndex = CErrorStateMap::StartIndex(EErrorStates::eAttitude_);
  Eigen::Matrix<float, 2, 3> CnbFirstTwoRows = korCnb.block<2, 3>(0, 0);

  orNoiseCovarianceMatrix.block<2, 2>(iStateIndex, iStateIndex) = ((CnbFirstTwoRows * oLambdaGyro) * CnbFirstTwoRows.transpose()) * oEpochAuxData_.fEpochDeltaTime_;

  // Set accel and gyro bias blocks

  const int kiAccelBiasStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelBias_);
  const int kiGyroBiasStartIndex = CErrorStateMap::StartIndex(EErrorStates::eGyroBias_);
  const int kiGyroScaleFactorStartIndex = CErrorStateMap::StartIndex(EErrorStates::eGyroScaleFactor_);
  const int kiAccelScaleFactorStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelScaleFactor_);
  const int kiAccelerationNedStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelerationNed_);

  const SCorrelationTime& korMarkovProcessConstants = CKfTuningParamsDatabase::GetParams(keImuId_).oMarkovProcessConstants_;
  const auto& korInitialStd = CKfTuningParamsDatabase::GetParams(keImuId_).oInitialStd_;

  for (int iRow = 0; iRow < 3; ++iRow)
  {
    iStateIndex = kiAccelBiasStartIndex + iRow;
    orNoiseCovarianceMatrix(iStateIndex, iStateIndex) = korNoiseVar.oAccelBiasNoiseVar_(iRow) * oEpochAuxData_.fEpochDeltaTime_;

    iStateIndex = kiGyroBiasStartIndex + iRow;
    orNoiseCovarianceMatrix(iStateIndex, iStateIndex) = korNoiseVar.oGyroBiasNoiseVar_(iRow) * oEpochAuxData_.fEpochDeltaTime_;

    iStateIndex = kiAccelScaleFactorStartIndex + iRow;
    orNoiseCovarianceMatrix(iStateIndex, iStateIndex) = korNoiseVar.oAccelScaleFactorNoiseVar_(iRow) * oEpochAuxData_.fEpochDeltaTime_;

    iStateIndex = kiGyroScaleFactorStartIndex + iRow;
    orNoiseCovarianceMatrix(iStateIndex, iStateIndex) = korNoiseVar.oGyroScaleFactorNoiseVar_(iRow) * oEpochAuxData_.fEpochDeltaTime_;

    iStateIndex = kiAccelerationNedStartIndex + iRow;
    const float kfAccelerationNoiseVar = (2.0F * (korInitialStd.oAccelerationNed_(iRow) * korInitialStd.oAccelerationNed_(iRow))) / korMarkovProcessConstants.oAccelerationNed_(iRow);
    orNoiseCovarianceMatrix(iStateIndex, iStateIndex) = kfAccelerationNoiseVar * oEpochAuxData_.fEpochDeltaTime_;
  }
}

void CBahrsFilter::systemMatrixTimesDeltaTime(CCovarianceMatrix_t& orMatrix)
{
  Eigen::Matrix3f oCnbTimesDeltaTime = oEpochAuxData_.fEpochDeltaTime_ * oEpochAuxData_.oCnb_;
  Eigen::Vector3f oSpecificForceNTimesDeltaTime = oCnbTimesDeltaTime * oEpochAuxData_.oMeanCompensatedSpecificForce_;

  orMatrix.setZero();

  static constexpr float skfTwoShulerSquared = 2.0F * 1.56e-6F;

  // The row corresponding to height error
  int iRow = CErrorStateMap::StartIndex(EErrorStates::eHeight_);
  int iCol = CErrorStateMap::StartIndex(EErrorStates::eVelocityDown_);

  orMatrix(iRow, iCol) = -oEpochAuxData_.fEpochDeltaTime_;

  if (true == oPersistentAuxData_.bHeightDiverged_)
  {
    orMatrix.block<1, BAHRS_FILTER_ERROR_STATE_LEN>(iRow, 0).setZero();
  }

  // The row corresponding to velocity error
  iRow = CErrorStateMap::StartIndex(EErrorStates::eVelocityDown_);

  iCol = CErrorStateMap::StartIndex(EErrorStates::eHeight_);

  orMatrix(iRow, iCol) = -skfTwoShulerSquared * oEpochAuxData_.fEpochDeltaTime_;

  iCol = CErrorStateMap::StartIndex(EErrorStates::eAttitude_);
  orMatrix(iRow, iCol) = oSpecificForceNTimesDeltaTime(1);
  orMatrix(iRow, iCol + 1) = -oSpecificForceNTimesDeltaTime(0);

  iCol = CErrorStateMap::StartIndex(EErrorStates::eAccelBias_);
  orMatrix(iRow, iCol) = oCnbTimesDeltaTime(2, 0);
  orMatrix(iRow, iCol + 1) = oCnbTimesDeltaTime(2, 1);
  orMatrix(iRow, iCol + 2) = oCnbTimesDeltaTime(2, 2);

  iCol = CErrorStateMap::StartIndex(EErrorStates::eAccelScaleFactor_);
  orMatrix(iRow, iCol) = oCnbTimesDeltaTime(2, 0) * oFilteredSpecificForce_(eAxisX);
  orMatrix(iRow, iCol + 1) = oCnbTimesDeltaTime(2, 1) * oFilteredSpecificForce_(eAxisY);
  orMatrix(iRow, iCol + 2) = oCnbTimesDeltaTime(2, 2) * oFilteredSpecificForce_(eAxisZ);

  if (true == oPersistentAuxData_.bHeightDiverged_)
  {
    orMatrix.block<1, BAHRS_FILTER_ERROR_STATE_LEN>(iRow, 0).setZero();
  }

  // The rows corresponding to orientation error
  iRow = CErrorStateMap::StartIndex(EErrorStates::eAttitude_);
  iCol = CErrorStateMap::StartIndex(EErrorStates::eGyroBias_);
  orMatrix.block<2, 3>(iRow, iCol) = oCnbTimesDeltaTime.block<2, 3>(0, 0);

  iCol = CErrorStateMap::StartIndex(EErrorStates::eGyroScaleFactor_);
  orMatrix(iRow, iCol) = oCnbTimesDeltaTime(0, 0) * oImuBuffer_(2).oAngularRate_(eAxisX);
  orMatrix(iRow, iCol + 1) = oCnbTimesDeltaTime(0, 1) * oImuBuffer_(2).oAngularRate_(eAxisY);
  orMatrix(iRow, iCol + 2) = oCnbTimesDeltaTime(0, 2) * oImuBuffer_(2).oAngularRate_(eAxisZ);
  orMatrix(iRow + 1, iCol) = oCnbTimesDeltaTime(1, 0) * oImuBuffer_(2).oAngularRate_(eAxisX);
  orMatrix(iRow + 1, iCol + 1) = oCnbTimesDeltaTime(1, 1) * oImuBuffer_(2).oAngularRate_(eAxisY);
  orMatrix(iRow + 1, iCol + 2) = oCnbTimesDeltaTime(1, 2) * oImuBuffer_(2).oAngularRate_(eAxisZ);

  const int kiAccelBiasStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelBias_);
  const int kiGyroBiasStartIndex = CErrorStateMap::StartIndex(EErrorStates::eGyroBias_);
  const int kiAccelScaleFactorStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelScaleFactor_);
  const int kiGyroScaleFactorStartIndex = CErrorStateMap::StartIndex(EErrorStates::eGyroScaleFactor_);
  const int kiAccelerationNedStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelerationNed_);

  const SCorrelationTime& korMarkovProcessConstants = CKfTuningParamsDatabase::GetParams(keImuId_).oMarkovProcessConstants_;

  for (iRow = 0; iRow < 3; ++iRow)
  {
      int32_t iStateIndex = kiAccelBiasStartIndex + iRow;
      orMatrix(iStateIndex, iStateIndex) = -1.0F / korMarkovProcessConstants.oAccelBias_(iRow) * oEpochAuxData_.fEpochDeltaTime_;

      iStateIndex = kiGyroBiasStartIndex + iRow;
      orMatrix(iStateIndex, iStateIndex) = -1.0F / korMarkovProcessConstants.oGyroBias_(iRow) * oEpochAuxData_.fEpochDeltaTime_;

      iStateIndex = kiAccelScaleFactorStartIndex + iRow;
      orMatrix(iStateIndex, iStateIndex) = -1.0F / korMarkovProcessConstants.oAccelScaleFactor_(iRow) * oEpochAuxData_.fEpochDeltaTime_;

      iStateIndex = kiGyroScaleFactorStartIndex + iRow;
      orMatrix(iStateIndex, iStateIndex) = -1.0F / korMarkovProcessConstants.oGyroScaleFactor_(iRow) * oEpochAuxData_.fEpochDeltaTime_;

      iStateIndex = kiAccelerationNedStartIndex + iRow;
      orMatrix(iStateIndex, iStateIndex) = -1.0F / korMarkovProcessConstants.oAccelerationNed_(iRow) * oEpochAuxData_.fEpochDeltaTime_;
  }
}

SBahrsState CBahrsFilter::stateDerivative(const Eigen::Vector3f& korSpecificForce, const Eigen::Vector3f& korAngularRate, const SCorrelationTime& korCorrTime, const SBahrsState& korState)
{
  SBahrsState oStateDerivative;

  oStateDerivative.fHeight_ = -korState.fVelocityDown_;

  const CQuaternion& korQ = korState.oQuaternionBodyToNed_;
  float fC31 = 2.0F * (korQ.X() * korQ.Z() - korQ.W() * korQ.Y());
  float fC32 = 2.0F * (korQ.Y() * korQ.Z() + korQ.W() * korQ.X());
  float fC33 = 1 - 2.0F * (korQ.X() * korQ.X() + korQ.Y() * korQ.Y());

  oStateDerivative.fVelocityDown_ = fC31 * korSpecificForce(eAxisX) + fC32 * korSpecificForce(eAxisY) + fC33 * korSpecificForce(eAxisZ) + skfGravity_;
  oStateDerivative.oQuaternionBodyToNed_ = korState.oQuaternionBodyToNed_ * CQuaternion(0.5F * korAngularRate);

  for (int32_t iRow = 0; iRow < 3; ++iRow)
  {
      oStateDerivative.oAccelerometerBias_(iRow) = -1.0F / korCorrTime.oAccelBias_(iRow) * korState.oAccelerometerBias_(iRow);
      oStateDerivative.oGyroscopeBias_(iRow) = -1.0F / korCorrTime.oGyroBias_(iRow) * korState.oGyroscopeBias_(iRow);

      oStateDerivative.oAccelerometerScaleFactor_(iRow) = -1.0F / korCorrTime.oAccelScaleFactor_(iRow) * (korState.oAccelerometerScaleFactor_(iRow) - 1.0F);
      oStateDerivative.oGyroscopeScaleFactor_(iRow) = -1.0F / korCorrTime.oGyroScaleFactor_(iRow) * (korState.oGyroscopeScaleFactor_(iRow) - 1.0F);

      oStateDerivative.oAccelerationNed_(iRow) = -1.0F / korCorrTime.oAccelerationNed_(iRow) * korState.oAccelerationNed_(iRow);
  }

  return oStateDerivative;
}

SBahrsState CBahrsFilter::predictStateRk4(const CBahrsFilter::CImuBuffer3_t& korImuBuffer, float fDeltaTime, const SCorrelationTime& korCorrTime, const SBahrsState& korPreviousState)
{
  SBahrsState oNewState = korPreviousState;
  float fDeltaTimeBySix = fDeltaTime / 6.0F;
  float fDeltaTimeByThree = fDeltaTime / 3.0F;
  float fDeltaTimeByTwo = fDeltaTime / 2.0F;

  SBahrsState oK1 = stateDerivative(korImuBuffer(0).oSpecificForce_, korImuBuffer(0).oAngularRate_, korCorrTime, korPreviousState);
  oNewState += fDeltaTimeBySix * oK1;

  SBahrsState oK2 = stateDerivative(korImuBuffer(1).oSpecificForce_, korImuBuffer(1).oAngularRate_, korCorrTime,(fDeltaTimeByTwo * oK1) + korPreviousState);
  oNewState += fDeltaTimeByThree * oK2;

  oK1 = stateDerivative(korImuBuffer(1).oSpecificForce_, korImuBuffer(1).oAngularRate_, korCorrTime, (fDeltaTimeByTwo * oK2) + korPreviousState);
  oNewState += fDeltaTimeByThree * oK1;

  oK2 = stateDerivative(korImuBuffer(2).oSpecificForce_, korImuBuffer(2).oAngularRate_, korCorrTime, (fDeltaTime * oK1) + korPreviousState);
  oNewState += fDeltaTimeBySix * oK2;

  oNewState.oQuaternionBodyToNed_.Normalize();

  return oNewState;
}

const CBlockMatrixMap& CBahrsFilter::getSystemMatrixBlockMap()
{
  return skoSystemMatrixBlockMap_;
}

const CBlockMatrixMap& CBahrsFilter::getTransposedSystemMatrixBlockMap()
{
  return skoTransposedSystemMatrixBlockMap_;
}

bool CBahrsFilter::initializeState()
{
  bool bStatus = true;
  SBahrsState oInitialState;

  float fTmp = std::fabs(oImuBuffer_(2).oSpecificForce_.norm() - oFilteredSpecificForce_.norm());

  if (fTmp < koConfig_.fThresholdFilteredMinusMeasuredSpecificForceNorm_)
  {
    oPersistentAuxData_.uStandstillCounter_++;
  }
  else
  {
    oPersistentAuxData_.uStandstillCounter_ = 0U;
  }

  fTmp = std::fabs(oFilteredSpecificForce_.norm() - skfGravity_);

  if ((oPersistentAuxData_.uStandstillCounter_ < koConfig_.uStandstillCounterThreshold_) ||
      (fTmp > koConfig_.fThresholdSpecificForceNormMinusGravity_))
  {
    bStatus = false;
  }

  float fRoll = 0.0F, fPitch = 0.0F;

  if (true == bStatus)
  {
    const auto oMeanSpecificForce = (1.0F / 3.0F) * (oImuBuffer_(0).oSpecificForce_ + oImuBuffer_(1).oSpecificForce_ + oImuBuffer_(2).oSpecificForce_);
    NNavigationUtilities::EulerFromSpecificForce(oMeanSpecificForce, fRoll, fPitch);
  }

  float fHeight = 0.0F;

  if (true == bStatus)
  {
    oInitialState.oQuaternionBodyToNed_ = NNavigationUtilities::QuaternionFromEuler(fRoll, fPitch, 0.0F);

    fHeight = NNavigationUtilities::HeightFromPressure(oPressureBuffer_(2).fPressure_);

    if (true == std::isnan(fHeight))
    {
      bStatus = false;
    }
  }

  if (true == bStatus)
  {
    oInitialState.fHeight_ = fHeight;
    oInitialState.fVelocityDown_ = 0.0F;

    oInitialState.oAccelerometerBias_.setZero();
    oInitialState.oGyroscopeBias_.setZero();
    oInitialState.oAccelerometerScaleFactor_.setOnes();
    oInitialState.oGyroscopeScaleFactor_.setOnes();
    oInitialState.oAccelerationNed_.setZero();

    oStateVector_ = oInitialState;
  }

  return bStatus;
}

bool CBahrsFilter::initializeCovariance()
{
  CErrorState_t oInitialErrorVariance;
  const SBahrsStateStd& korInitialStd = CKfTuningParamsDatabase::GetParams(keImuId_).oInitialStd_;

  int iIndex = CErrorStateMap::StartIndex(EErrorStates::eHeight_);
  oInitialErrorVariance(iIndex) = korInitialStd.fHeight_ * korInitialStd.fHeight_;

  iIndex = CErrorStateMap::StartIndex(EErrorStates::eVelocityDown_);
  oInitialErrorVariance(iIndex) = korInitialStd.fVelocityDown_ * korInitialStd.fVelocityDown_;

  int iAttitudeStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAttitude_);

  oInitialErrorVariance(iAttitudeStartIndex) = korInitialStd.oAttitude_(0) * korInitialStd.oAttitude_(0);
  oInitialErrorVariance(iAttitudeStartIndex + 1) = korInitialStd.oAttitude_(1) * korInitialStd.oAttitude_(1);

  const int kiAccelBiasStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelBias_);
  const int kiGyroBiasStartIndex = CErrorStateMap::StartIndex(EErrorStates::eGyroBias_);
  const int kiAccelScaleFactorStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelScaleFactor_);
  const int kiGyroScaleFactorStartIndex = CErrorStateMap::StartIndex(EErrorStates::eGyroScaleFactor_);
  const int kiAccelerationNedStartIndex = CErrorStateMap::StartIndex(EErrorStates::eAccelerationNed_);

  for (int iRow = 0; iRow < 3; ++iRow)
  {
    iIndex = kiAccelBiasStartIndex + iRow;
    oInitialErrorVariance(iIndex) = korInitialStd.oAccelerometerBias_(iRow) * korInitialStd.oAccelerometerBias_(iRow);

    iIndex = kiGyroBiasStartIndex + iRow;
    oInitialErrorVariance(iIndex) = korInitialStd.oGyroscopeBias_(iRow) * korInitialStd.oGyroscopeBias_(iRow);

    iIndex = kiAccelScaleFactorStartIndex + iRow;
    oInitialErrorVariance(iIndex) = korInitialStd.oAccelerometerScaleFactor_(iRow) * korInitialStd.oAccelerometerScaleFactor_(iRow);

    iIndex = kiGyroScaleFactorStartIndex + iRow;
    oInitialErrorVariance(iIndex) = korInitialStd.oGyroscopeScaleFactor_(iRow) * korInitialStd.oGyroscopeScaleFactor_(iRow);

    iIndex = kiAccelerationNedStartIndex + iRow;
    oInitialErrorVariance(iIndex) = korInitialStd.oAccelerationNed_(iRow) * korInitialStd.oAccelerationNed_(iRow);
  }

  oCovariance_.setZero();
  oCovariance_.diagonal() = oInitialErrorVariance;

  return true;
}

void CBahrsFilter::prepareObservations()
{
  oObservationDatabase_.Clear();
  addAltitudeObservation();
  addGravityObservation();
}

void CBahrsFilter::correctTotalState()
{
  oStateVector_.fHeight_ += CErrorStateMap::Height(oErrorState_);
  oStateVector_.fVelocityDown_ += CErrorStateMap::VelocityDown(oErrorState_);

  Eigen::Vector2f oAttitudeError = CErrorStateMap::Attitude(oErrorState_);
  CQuaternion oQuaternionCorrection = NNavigationUtilities::QuaternionFromEuler(oAttitudeError(0), oAttitudeError(1), 0.0F);
  oStateVector_.oQuaternionBodyToNed_ = oQuaternionCorrection * oStateVector_.oQuaternionBodyToNed_;
  oStateVector_.oQuaternionBodyToNed_.Normalize();

  oStateVector_.oAccelerometerBias_ += CErrorStateMap::AccelBias(oErrorState_);
  oStateVector_.oGyroscopeBias_ += CErrorStateMap::GyroBias(oErrorState_);
  oStateVector_.oAccelerometerScaleFactor_ += CErrorStateMap::AccelScaleFactor(oErrorState_);
  oStateVector_.oGyroscopeScaleFactor_ += CErrorStateMap::GyroScaleFactor(oErrorState_);
  oStateVector_.oAccelerationNed_ += CErrorStateMap::AccelerationNed(oErrorState_);

  oErrorState_.setZero();
}

void CBahrsFilter::postUpdateActions()
{
  handleHeightDivergence();
  handleAttitudeDivergence();
}

void CBahrsFilter::addAltitudeObservation()
{
  NFusionLibCommon::SBarometerData oPressureData = oPressureBuffer_(2);

  if ((uLastUsedPressureTimestampUs_ != oPressureData.uTimestampUs_) &&
      (oPressureData.uTimestampUs_ <= uFilterTimeUs_))
  {
    float fDeltaTime = 1e-6F * static_cast<float>(uFilterTimeUs_ - oPressureData.uTimestampUs_);

    if (fDeltaTime <= koConfig_.fMaxPressureDataAge_)
    {
      float fMeasurement = NNavigationUtilities::HeightFromPressure(oPressureData.fPressure_);
      float fMeasVar = NNavigationUtilities::PartialDerivativeHeightWrtPressure(oPressureData.fPressure_);

      if ((false == std::isnan(fMeasurement)) && (false == std::isnan(fMeasVar)))
      {
        Eigen::Matrix<float, 1, BAHRS_FILTER_ERROR_STATE_LEN> oMeasMatrix;

        oMeasMatrix.setZero();

        int iCol = CErrorStateMap::StartIndex(EErrorStates::eHeight_);
        oMeasMatrix(0, iCol) = 1.0F;

        fMeasVar *= fMeasVar;
        fMeasVar *= CKfTuningParamsDatabase::GetPressureNoiseVar(kePressureSensorId_);
        fMeasVar += 2.25F; // Account for slow variation of the measurement. TODO: model colored noise.

        oObservationDatabase_.Add(fMeasurement,
                                  oStateVector_.fHeight_,
                                  fMeasVar,
                                  1.0F / koConfig_.fNominalPressureDeltaTime_,
                                  oMeasMatrix);

        uLastUsedPressureTimestampUs_ = oPressureData.uTimestampUs_;
      }
    }
  }
}

void CBahrsFilter::addGravityObservation()
{
  // We check for the flag because we do not want to update with old data
  // while the filter extrapolates during IMU data outage.
  if (false == oEpochAuxData_.bIsExtrapolating_)
  {
    const auto& korParams = CKfTuningParamsDatabase::GetParams(keImuId_);

    if ((std::fabs(oEpochAuxData_.fIndicator1) <= korParams.fGravityUpdateThreshold1_) &&
        (std::fabs(oEpochAuxData_.fIndicator2) <= korParams.fGravityUpdateThreshold2_))
    {
      const Eigen::Vector3f koSpecificForceN = oEpochAuxData_.oCnb_ * oEpochAuxData_.oLatestCompensatedSpecificForce_;
      const Eigen::Vector3f koFilteredSpecificForceN = oEpochAuxData_.oCnb_ * oFilteredSpecificForce_;
      Eigen::Matrix<float, 1, BAHRS_FILTER_ERROR_STATE_LEN> oMeasMatrix; 

      // Add f_north component
      oMeasMatrix.setZero();

      int iCol = CErrorStateMap::StartIndex(EErrorStates::eAttitude_);
      oMeasMatrix(0, iCol + 1) = koFilteredSpecificForceN(2);

      iCol = CErrorStateMap::StartIndex(EErrorStates::eAccelBias_);
      oMeasMatrix(0, iCol) = oEpochAuxData_.oCnb_(0, 0);
      oMeasMatrix(0, iCol + 1) = oEpochAuxData_.oCnb_(0, 1);
      oMeasMatrix(0, iCol + 2) = oEpochAuxData_.oCnb_(0, 2);

      iCol = CErrorStateMap::StartIndex(EErrorStates::eAccelScaleFactor_);
      oMeasMatrix(0, iCol) = oEpochAuxData_.oCnb_(0, 0) * oFilteredSpecificForce_(eAxisX);
      oMeasMatrix(0, iCol + 1) = oEpochAuxData_.oCnb_(0, 1) * oFilteredSpecificForce_(eAxisY);
      oMeasMatrix(0, iCol + 2) = oEpochAuxData_.oCnb_(0, 2) * oFilteredSpecificForce_(eAxisZ);

      iCol = CErrorStateMap::StartIndex(EErrorStates::eAccelerationNed_);
      oMeasMatrix(0, iCol) = -1.0F;

      const float kfMeasVar = korParams.fGravityObservationVar_ + oEpochAuxData_.fSpecificForceVariance_;
      const float kfVarianceScale = 1.0F / koConfig_.fNominalDeltaTime_;

      oObservationDatabase_.Add(0.0F,
                                koSpecificForceN(0) - oStateVector_.oAccelerationNed_(0),
                                kfMeasVar,
                                kfVarianceScale,
                                oMeasMatrix,
                                false);

      // Add f_east component
      oMeasMatrix.setZero();

      iCol = CErrorStateMap::StartIndex(EErrorStates::eAttitude_);
      oMeasMatrix(0, iCol) = -koFilteredSpecificForceN(2);

      iCol = CErrorStateMap::StartIndex(EErrorStates::eAccelBias_);
      oMeasMatrix(0, iCol) = oEpochAuxData_.oCnb_(1, 0);
      oMeasMatrix(0, iCol + 1) = oEpochAuxData_.oCnb_(1, 1);
      oMeasMatrix(0, iCol + 2) = oEpochAuxData_.oCnb_(1, 2);

      iCol = CErrorStateMap::StartIndex(EErrorStates::eAccelScaleFactor_);
      oMeasMatrix(0, iCol) = oEpochAuxData_.oCnb_(1, 0) * oFilteredSpecificForce_(eAxisX);
      oMeasMatrix(0, iCol + 1) = oEpochAuxData_.oCnb_(1, 1) * oFilteredSpecificForce_(eAxisY);
      oMeasMatrix(0, iCol + 2) = oEpochAuxData_.oCnb_(1, 2) * oFilteredSpecificForce_(eAxisZ);

      iCol = CErrorStateMap::StartIndex(EErrorStates::eAccelerationNed_);
      oMeasMatrix(0, iCol + 1) = -1.0F;

      oObservationDatabase_.Add(0.0F,
                                koSpecificForceN(1) - oStateVector_.oAccelerationNed_(1),
                                kfMeasVar,
                                kfVarianceScale,
                                oMeasMatrix,
                                false);
    }
  }
}

void CBahrsFilter::handleHeightDivergence()
{
  int iRowHeight = CErrorStateMap::StartIndex(EErrorStates::eHeight_);
  int iRowVelocityDown = CErrorStateMap::StartIndex(EErrorStates::eVelocityDown_);

  float fHeightVar = oCovariance_(iRowHeight, iRowHeight);

  if ((false == oPersistentAuxData_.bHeightDiverged_) && (fHeightVar >= koConfig_.fMaxHeightVariance_))
  {
    oPersistentAuxData_.bHeightDiverged_ = true;
  }
  else if ((true == oPersistentAuxData_.bHeightDiverged_) && (fHeightVar < koConfig_.fMaxHeightVariance_))
  {
    oPersistentAuxData_.bHeightDiverged_ = false;
  }
  else
  {
    // Do nothing
  }

  if (true == oPersistentAuxData_.bHeightDiverged_)
  {
    oCovariance_.block<BAHRS_FILTER_ERROR_STATE_LEN, 1>(0, iRowHeight).setZero();
    oCovariance_.block<1, BAHRS_FILTER_ERROR_STATE_LEN>(iRowHeight, 0).setZero();
    oCovariance_.block<BAHRS_FILTER_ERROR_STATE_LEN, 1>(0, iRowVelocityDown).setZero();
    oCovariance_.block<1, BAHRS_FILTER_ERROR_STATE_LEN>(iRowVelocityDown, 0).setZero();
    oCovariance_(iRowHeight, iRowHeight) = 9e6F; // 3000 m standard deviation
    oCovariance_(iRowVelocityDown, iRowVelocityDown) = 9e4F; // 300 m/s standard deviation
  }
}

void CBahrsFilter::handleAttitudeDivergence()
{
  int iRowAttN = CErrorStateMap::StartIndex(EErrorStates::eAttitude_);
  int iRowAttE = iRowAttN + 1;

  if ((oCovariance_(iRowAttN, iRowAttN) > koConfig_.fAttitudeDivergenceVarianceThreshold_) ||
      (oCovariance_(iRowAttE, iRowAttE) > koConfig_.fAttitudeDivergenceVarianceThreshold_))
  {
    Reset();
  }
}
