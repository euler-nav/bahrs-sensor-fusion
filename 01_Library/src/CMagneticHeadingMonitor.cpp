/// @file CMagneticHeadingMonitor.cpp
/// @brief Implementation of the monitor class for magnetic heading output.
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CMagneticHeadingMonitor.h"
#include "NavigationUtilities.h"
#include "CMathConstants.h"
#include <cmath>

namespace NMagneticHeadingMonitor::NInternal
{

float normalizeHeading(float fHeading)
{
  using CMathConstants = NNavigationUtilities::CMathConstants;

  fHeading = std::fmod(fHeading, CMathConstants::skfTwoPi_);

  if (fHeading < 0.0F)
  {
    fHeading += CMathConstants::skfTwoPi_;
  }

  return fHeading;
}

void adjustHeadingToReference(float& frHeading, float fReferenceHeading)
{
  using CMathConstants = NNavigationUtilities::CMathConstants;

  float fDeltaHeading = frHeading - fReferenceHeading;

  if (std::abs(fDeltaHeading) > CMathConstants::skfPi_)
  {
    fDeltaHeading = std::fmod(fDeltaHeading + CMathConstants::skfPi_, CMathConstants::skfTwoPi_);

    if (fDeltaHeading < 0.0F)
    {
      fDeltaHeading += CMathConstants::skfTwoPi_;
    }

    fDeltaHeading -= CMathConstants::skfPi_;
    frHeading = fReferenceHeading + fDeltaHeading;
  }
}

} // namespace NMagneticHeadingMonitor::NInternal

static_assert(std::is_same_v<NMagneticHeadingMonitorApi::CRedundantInputData, CMagneticHeadingMonitorBahrsV2::RedundantInputData>, "Error: CMagneticHeadingMonitor mismatch of input type declarations.");
static_assert(std::is_same_v<NMagneticHeadingMonitorApi::COutputData, CMagneticHeadingMonitorBahrsV2::OutputData>, "Error: CMagneticHeadingMonitor mismatch of output type declarations.");

static_assert(std::is_same_v<NMagneticHeadingMonitorApi::CRedundantInputData, CMagneticHeadingMonitorBahrsV3::RedundantInputData>, "Error: CMagneticHeadingMonitor mismatch of input type declarations.");
static_assert(std::is_same_v<NMagneticHeadingMonitorApi::COutputData, CMagneticHeadingMonitorBahrsV3::OutputData>, "Error: CMagneticHeadingMonitor mismatch of output type declarations.");
