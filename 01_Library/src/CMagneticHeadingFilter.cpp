/// @file CMagneticHeadingFilter.cpp
/// @brief Implementation of the magnetic heading filter class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CMagneticHeadingFilter.h"
#include "NavigationUtilities.h"
#include "CMathConstants.h"
#include <cmath>

CMagneticHeadingFilter::CMagneticHeadingFilter(NFusionLibCommon::ESensorId eMagnetometerId)
  : keMagnetometerId_(eMagnetometerId)
{
}

void CMagneticHeadingFilter::SetInput(uint64_t uAttitudeTimeUs, float fRoll, float fPitch)
{
  oAttitudeTmp_.fPitch_ = fPitch;
  oAttitudeTmp_.fRoll_ = fRoll;
  oAttitudeTmp_.uAttitudeTimeUs_ = uAttitudeTimeUs;
  oAttitudeTmp_.bValid_ = true;
}

void CMagneticHeadingFilter::PrepareInputs()
{
  oAttitude_ = oAttitudeTmp_;
}

void CMagneticHeadingFilter::Step(uint64_t uCurrentTimeUs_, const NFusionLibCommon::SMagnetometerData& korMagnetometerData)
{
  const bool kbValidMagnetometerData = korMagnetometerData.bValid_;
  const bool kbMatchingMagnetometerId = (korMagnetometerData.eSensorId_ == keMagnetometerId_);

  if (kbValidMagnetometerData && kbMatchingMagnetometerId && oAttitude_.bValid_)
  {
    uint64_t uMagnetometerDataAge = static_cast<uint64_t>(std::abs(NNavigationUtilities::DiffOfUnsigned(uCurrentTimeUs_, korMagnetometerData.uTimestampUs_)));
    uint64_t uAttitudeDataAge = static_cast<uint64_t>(std::abs(NNavigationUtilities::DiffOfUnsigned(uCurrentTimeUs_, oAttitude_.uAttitudeTimeUs_)));

    if ((uMagnetometerDataAge <= skuMaxInputAgeUs_) &&
        (uAttitudeDataAge <= skuMaxInputAgeUs_))
    {
      float newHeading = NNavigationUtilities::HeadingFromMagnetometer(korMagnetometerData.oInductionVectorInGauss_,
                                                                                       oAttitude_.fRoll_,
                                                                                       oAttitude_.fPitch_);

      using CMathConstants = NNavigationUtilities::CMathConstants;

      if (!std::isnan(newHeading))
      {
        if (bIsFilterInitialized_)
        {
          float fDeltaHeading = newHeading - fFilteredHeading_;

          if (fDeltaHeading > CMathConstants::skfPi_)
          {
            fDeltaHeading -= CMathConstants::skfTwoPi_;
          }
          else if (fDeltaHeading < -CMathConstants::skfPi_)
          {
            fDeltaHeading += CMathConstants::skfTwoPi_;
          }
          else
          {
            // do nothing
          }

          fFilteredHeading_ = fFilteredHeading_ + skfAlpha_ * fDeltaHeading;

          if (fFilteredHeading_ > CMathConstants::skfPi_)
          {
            fFilteredHeading_ -= CMathConstants::skfTwoPi_;
          }
          else if (fFilteredHeading_ < -CMathConstants::skfPi_)
          {
            fFilteredHeading_ += CMathConstants::skfTwoPi_;
          }
          else
          {
            // do nothing
          }
        }
        else
        {
          fFilteredHeading_ = newHeading;
          bIsFilterInitialized_ = true;
        }

        oOutput_.bValid_ = true;
        oOutput_.uTimestampUs_ = uCurrentTimeUs_;
        oOutput_.fMagneticHeading_ = fmodf(fFilteredHeading_, CMathConstants::skfTwoPi_);

        if (oOutput_.fMagneticHeading_ < 0.0F)
        {
          oOutput_.fMagneticHeading_ += CMathConstants::skfTwoPi_;
        }
      }
    }
    else
    {
      Reset();
    }
  }
}

NMagneticHeadingFilterApi::SOutputData CMagneticHeadingFilter::GetOutput()
{
  return oOutput_;
}

void CMagneticHeadingFilter::Reset()
{
  oAttitude_ = SAttitudeData();
  oAttitudeTmp_ = SAttitudeData();
  oOutput_ = NMagneticHeadingFilterApi::SOutputData();
  bIsFilterInitialized_ = false;
  fFilteredHeading_ = 0.0F;
}
