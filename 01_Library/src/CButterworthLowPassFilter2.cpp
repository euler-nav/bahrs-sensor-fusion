/// @file CButterworthLowPassFilter2.cpp
/// @brief Implementation of a 2nd order Butterworth low-pass filter.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CButterworthLowPassFilter2.h"

#include <cassert>
#include <cmath>

#include "CMathConstants.h"

using CMathConstants = NNavigationUtilities::CMathConstants;

CButterworthLowPassFilter2::CButterworthLowPassFilter2(float fCutoffFrequencyHz, float fSamplingFrequencyHz)
{
  Configure(fCutoffFrequencyHz, fSamplingFrequencyHz);
}

float CButterworthLowPassFilter2::Get() const
{
  return fFilteredSignal_;
}

void CButterworthLowPassFilter2::Add(float fNewValue)
{
  if (false == bIsInitialized_)
  {
    oState_ = initializeStateWithoutTransient(fNewValue, oCoefficients_);
    bIsInitialized_ = true;
  }

  fFilteredSignal_ = oCoefficients_.fB0_ * fNewValue +
                     oCoefficients_.fB1_ * oState_.fInput1_ +
                     oCoefficients_.fB2_ * oState_.fInput2_ -
                     oCoefficients_.fA1_ * oState_.fOutput1_ -
                     oCoefficients_.fA2_ * oState_.fOutput2_;

  oState_.fInput2_ = oState_.fInput1_;
  oState_.fInput1_ = fNewValue;
  oState_.fOutput2_ = oState_.fOutput1_;
  oState_.fOutput1_ = fFilteredSignal_;
}

void CButterworthLowPassFilter2::Reset()
{
  oState_ = SFilterState();
  fFilteredSignal_ = 0.0F;
  bIsInitialized_ = false;
}

void CButterworthLowPassFilter2::Configure(float fCutoffFrequencyHz, float fSamplingFrequencyHz)
{
  assert(std::isfinite(fCutoffFrequencyHz));
  assert(fCutoffFrequencyHz > 0.0F);
  assert(std::isfinite(fSamplingFrequencyHz));
  assert(fSamplingFrequencyHz > 0.0F);
  assert(fCutoffFrequencyHz < (0.5F * fSamplingFrequencyHz));

  oCoefficients_ = computeCoefficients(fCutoffFrequencyHz, fSamplingFrequencyHz);
  oState_ = SFilterState();
  fFilteredSignal_ = 0.0F;
  bIsInitialized_ = false;
}

CButterworthLowPassFilter2::SCoefficients CButterworthLowPassFilter2::computeCoefficients(float fCutoffFrequencyHz,
                                                                                          float fSamplingFrequencyHz)
{
  const float kfOmega = std::tan(CMathConstants::skfPi_ * fCutoffFrequencyHz / fSamplingFrequencyHz);
  const float kfOmega2 = kfOmega * kfOmega;
  const float kfC = 1.0F + CMathConstants::skfSqrt2_ * kfOmega + kfOmega2;

  SCoefficients oCoefficients;
  oCoefficients.fB0_ = kfOmega2 / kfC;
  oCoefficients.fB1_ = 2.0F * oCoefficients.fB0_;
  oCoefficients.fB2_ = oCoefficients.fB0_;
  oCoefficients.fA1_ = 2.0F * (kfOmega2 - 1.0F) / kfC;
  oCoefficients.fA2_ = (1.0F - CMathConstants::skfSqrt2_ * kfOmega + kfOmega2) / kfC;
  return oCoefficients;
}

CButterworthLowPassFilter2::SFilterState CButterworthLowPassFilter2::initializeStateWithoutTransient(float fInputValue,
                                                                                                     const SCoefficients& korCoefficients)
{
  SFilterState oState;
  const float kfSteadyStateOutput = ((korCoefficients.fB0_ + korCoefficients.fB1_ + korCoefficients.fB2_) /
                                     (1.0F + korCoefficients.fA1_ + korCoefficients.fA2_)) * fInputValue;

  oState.fInput1_ = fInputValue;
  oState.fInput2_ = fInputValue;
  oState.fOutput1_ = kfSteadyStateOutput;
  oState.fOutput2_ = kfSteadyStateOutput;
  return oState;
}