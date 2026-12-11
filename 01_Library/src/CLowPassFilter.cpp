/// @file CLowPassFilter.cpp
/// @brief Implementation of the low-pass filter class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CLowPassFilter.h"

CLowpassFilter::CLowpassFilter(float fCutoffFrequency, float fSamplingFrequency) :
  fAlpha_(computeLowpassFilterAplha(fCutoffFrequency, fSamplingFrequency))
{

}

float CLowpassFilter::Get()
{
  return fFilteredSignal_;
}

void CLowpassFilter::Add(float fNewValue)
{
  if (false == bIsInitialized_)
  {
    fFilteredSignal_ = fNewValue;
    bIsInitialized_ = true;
  }
  else
  {
    fFilteredSignal_ = fFilteredSignal_ + fAlpha_ * (fNewValue - fFilteredSignal_);
  }
}

void CLowpassFilter::Reset()
{
  fFilteredSignal_ = 0.0F;
  bIsInitialized_ = false;
}

void CLowpassFilter::Configure(float fCutoffFrequency, float fSamplingFrequency)
{
  fAlpha_ = computeLowpassFilterAplha(fCutoffFrequency, fSamplingFrequency);
}

float CLowpassFilter::computeLowpassFilterAplha(float fCutoffFrequencyHz, float fSamplingFrequencyHz)
{
  float fRc = 1.0F / fCutoffFrequencyHz;
  float fDeltaTime = 1.0F / fSamplingFrequencyHz;

  return fDeltaTime / (fRc + fDeltaTime);
}
