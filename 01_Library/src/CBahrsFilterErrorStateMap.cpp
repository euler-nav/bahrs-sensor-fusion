/// @file CBahrsFilterErrorStateMap.cpp
/// @brief Implementation of the nested class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CBahrsFilter.h"


int CBahrsFilter::CErrorStateMap::StartIndex(EErrorStates eErrorState)
{
  int iIndex = 0;

  switch (eErrorState)
  {
  case EErrorStates::eHeight_:
    iIndex = skiHeightStartIndex_;
    break;
  case EErrorStates::eVelocityDown_:
    iIndex = skiVelocityDownStartIndex_;
    break;
  case EErrorStates::eAttitude_:
    iIndex = skiAttitudeStartIndex_;
    break;
  case EErrorStates::eAccelBias_:
    iIndex = skiAccelBiasStartIndex_;
    break;
  case EErrorStates::eGyroBias_:
    iIndex = skiGyroBiasStartIndex_;
    break;
  case EErrorStates::eAccelScaleFactor_:
    iIndex = skiAccelScaleFactorStartIndex_;
    break;
  case EErrorStates::eGyroScaleFactor_:
    iIndex = skiGyroScaleFactorStartIndex_;
    break;
  case EErrorStates::eAccelerationNed_:
    iIndex = skiAccelerationNedStartIndex_;
    break;
  default:
    assert(false);
    break;
  }

  return iIndex;
}

float CBahrsFilter::CErrorStateMap::Height(const CBahrsFilterBase::CErrorState_t& korErrorState)
{
  return korErrorState(StartIndex(EErrorStates::eHeight_));
}

float CBahrsFilter::CErrorStateMap::VelocityDown(const CBahrsFilterBase::CErrorState_t& korErrorState)
{
  return korErrorState(StartIndex(EErrorStates::eVelocityDown_));
}

Eigen::Vector2f CBahrsFilter::CErrorStateMap::Attitude(const CBahrsFilterBase::CErrorState_t& korErrorState)
{
  int iIndex = StartIndex(EErrorStates::eAttitude_);
  return Eigen::Vector2f(korErrorState(iIndex), korErrorState(iIndex + 1));
}

Eigen::Vector3f CBahrsFilter::CErrorStateMap::AccelBias(const CBahrsFilterBase::CErrorState_t& korErrorState)
{
  int iIndex = StartIndex(EErrorStates::eAccelBias_);
  return Eigen::Vector3f(korErrorState(iIndex), korErrorState(iIndex + 1), korErrorState(iIndex + 2));
}

Eigen::Vector3f CBahrsFilter::CErrorStateMap::GyroBias(const CBahrsFilterBase::CErrorState_t& korErrorState)
{
  int iIndex = StartIndex(EErrorStates::eGyroBias_);
  return Eigen::Vector3f(korErrorState(iIndex), korErrorState(iIndex + 1), korErrorState(iIndex + 2));
}

Eigen::Vector3f CBahrsFilter::CErrorStateMap::AccelScaleFactor(const CBahrsFilterBase::CErrorState_t& korErrorState)
{
  int iIndex = StartIndex(EErrorStates::eAccelScaleFactor_);
  return Eigen::Vector3f(korErrorState(iIndex), korErrorState(iIndex + 1), korErrorState(iIndex + 2));
}

Eigen::Vector3f CBahrsFilter::CErrorStateMap::GyroScaleFactor(const CBahrsFilterBase::CErrorState_t& korErrorState)
{
  int iIndex = StartIndex(EErrorStates::eGyroScaleFactor_);
  return Eigen::Vector3f(korErrorState(iIndex), korErrorState(iIndex + 1), korErrorState(iIndex + 2));
}

Eigen::Vector3f CBahrsFilter::CErrorStateMap::AccelerationNed(const CBahrsFilterBase::CErrorState_t& korErrorState)
{
  int iIndex = StartIndex(EErrorStates::eAccelerationNed_);
  return Eigen::Vector3f(korErrorState(iIndex), korErrorState(iIndex + 1), korErrorState(iIndex + 2));
}
