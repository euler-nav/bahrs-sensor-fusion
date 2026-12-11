/// @file CBahrsFilterState.cpp
/// @brief Implementation of the BAHRS filter state class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "BahrsFilterApi.h"

NBahrsFilterApi::SBahrsState& NBahrsFilterApi::SBahrsState::operator+=(const NBahrsFilterApi::SBahrsState& korRight)
{
  this->fHeight_ += korRight.fHeight_;
  this->fVelocityDown_ += korRight.fVelocityDown_;
  this->oQuaternionBodyToNed_ += korRight.oQuaternionBodyToNed_;
  this->oAccelerometerBias_ += korRight.oAccelerometerBias_;
  this->oAccelerometerScaleFactor_ += korRight.oAccelerometerScaleFactor_;
  this->oGyroscopeBias_ += korRight.oGyroscopeBias_;
  this->oGyroscopeScaleFactor_ += korRight.oGyroscopeScaleFactor_;
  this->oAccelerationNed_ += korRight.oAccelerationNed_;
  return (*this);
}

NBahrsFilterApi::SBahrsState NBahrsFilterApi::SBahrsState::operator+(const NBahrsFilterApi::SBahrsState& korRight)
{
  SBahrsState oSum = (*this);
  return (oSum += korRight);
}

NBahrsFilterApi::SBahrsState NBahrsFilterApi::SBahrsState::operator*(float fScalar) const
{
  SBahrsState oScaledState = (*this);
  oScaledState.fHeight_ *= fScalar;
  oScaledState.fVelocityDown_ *= fScalar;
  oScaledState.oQuaternionBodyToNed_ *= fScalar;
  oScaledState.oAccelerometerBias_ *= fScalar;
  oScaledState.oAccelerometerScaleFactor_ *= fScalar;
  oScaledState.oGyroscopeBias_ *= fScalar;
  oScaledState.oGyroscopeScaleFactor_ *= fScalar;
  oScaledState.oAccelerationNed_ *= fScalar;
  return oScaledState;
}

NBahrsFilterApi::SBahrsState operator*(float fScalar, const NBahrsFilterApi::SBahrsState& korState)
{
  return korState * fScalar;
}
