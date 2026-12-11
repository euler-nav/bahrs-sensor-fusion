/// @file NavigationUtilities.cpp
/// @brief Implementation of different utility functions and classes related to navigation applications.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "NavigationUtilities.h"
#include <limits>
#include <math.h>
#include "CGeoConstants.h"
#include "CMathConstants.h"

float NNavigationUtilities::HeightFromPressure(float fPressurePascals)
{
  float fHeight;

  if ((fPressurePascals >= 127780.0F) || (fPressurePascals <= 22700.0F))
  {
    // We are either below 200m or higher than 11000m, so we return NaN
    fHeight = std::numeric_limits<float>::quiet_NaN();
  }
  else
  {
    // Geopotential height
    float fGeopotentialHeight = (std::pow(CGeoConstants::skfReferencePressure / fPressurePascals, (CGeoConstants::skfBeta * CGeoConstants::skfR) / CGeoConstants::skfGravity) - 1.0F) * \
      (CGeoConstants::skfReferenceTemperature / CGeoConstants::skfBeta);

    // Height above MSL
    fHeight = CGeoConstants::skfEarthRadius * fGeopotentialHeight / (CGeoConstants::skfEarthRadius - fGeopotentialHeight);
  }

  return fHeight;
}

float NNavigationUtilities::PartialDerivativeHeightWrtPressure(float fPressurePascals)
{
  float fDerivative;

  if ((fPressurePascals >= 127780.0F) || (fPressurePascals <= 22700.0F))
  {
    // We are either below 200m or higher than 11000m, so we return NaN
    fDerivative = std::numeric_limits<float>::quiet_NaN();
  }
  else
  {
    float fAlpha = (CGeoConstants::skfBeta * CGeoConstants::skfR) / CGeoConstants::skfGravity;
    float fC = CGeoConstants::skfReferenceTemperature / CGeoConstants::skfBeta;

    // Geopotential height
    float fTmp1 = std::pow(CGeoConstants::skfReferencePressure / fPressurePascals, fAlpha);
    float fGeopotentialHeight = (fTmp1 - 1.0F) * fC;

    float fTmp2 = CGeoConstants::skfEarthRadius / (CGeoConstants::skfEarthRadius - fGeopotentialHeight);
    fDerivative = -(((fAlpha * fC) * (fTmp2 * fTmp2)) * (fTmp1 / fPressurePascals));
  }

  return fDerivative;
}

void NNavigationUtilities::EulerFromSpecificForce(const Eigen::Vector3f& korSpecificForce, float& frRoll, float& frPitch)
{
  frRoll = std::atan2(-korSpecificForce(1), -korSpecificForce(2));
  frPitch = std::asin(korSpecificForce(0) / korSpecificForce.norm());
}

void NNavigationUtilities::EulerFromQuaternion(const CQuaternion& korQuaternion, float& frRoll, float& frPitch, float& frYaw)
{
  frRoll = std::atan2(2.0F * (korQuaternion.Y() * korQuaternion.Z() + korQuaternion.W() * korQuaternion.X()), 
                      1.0F - 2.0F * (korQuaternion.X() * korQuaternion.X() + korQuaternion.Y() * korQuaternion.Y()));

  frPitch = -std::asin(2.0F * (korQuaternion.X() * korQuaternion.Z() - korQuaternion.W() * korQuaternion.Y()));

  frYaw = std::atan2(2.0F * (korQuaternion.X() * korQuaternion.Y() + korQuaternion.W() * korQuaternion.Z()),
                     1.0F - 2.0F * (korQuaternion.Y() * korQuaternion.Y() + korQuaternion.Z() * korQuaternion.Z()));
}

float NNavigationUtilities::HeadingFromMagnetometer(const Eigen::Vector3f& korMagneticFieldVectorInGauss, float fRoll, float fPitch)
{
  float fMagneticHeading;

  if ((std::abs(fRoll) > CMathConstants::skfPi_) || (std::abs(fPitch) >= CMathConstants::skfHalfPi_))
  {
    fMagneticHeading = std::numeric_limits<float>::quiet_NaN();
  }
  else
  {
    Eigen::Vector3f oMagneticFieldLeveled = DcmFromQuaternion(QuaternionFromEuler(fRoll, fPitch, 0.0F)) * korMagneticFieldVectorInGauss;
    fMagneticHeading = std::atan2(-oMagneticFieldLeveled(1), oMagneticFieldLeveled(0));
  }

  return fMagneticHeading;
}

CQuaternion NNavigationUtilities::QuaternionFromEuler(float fRoll, float fPitch, float fYaw)
{
  CQuaternion oQuaternion;

  float cosHalfPhi = std::cos(0.5F * fRoll);
  float sinHalfPhi = std::sin(0.5F * fRoll);
  float cosHalfTheta = std::cos(0.5F * fPitch);
  float sinHalfTheta = std::sin(0.5F * fPitch);
  float cosHalfPsi = std::cos(0.5F * fYaw);
  float sinHalfPsi = std::sin(0.5F * fYaw);

  oQuaternion.W() = cosHalfPhi * cosHalfTheta * cosHalfPsi + sinHalfPhi * sinHalfTheta * sinHalfPsi;
  oQuaternion.X() = sinHalfPhi * cosHalfTheta * cosHalfPsi - cosHalfPhi * sinHalfTheta * sinHalfPsi;
  oQuaternion.Y() = cosHalfPhi * sinHalfTheta * cosHalfPsi + sinHalfPhi * cosHalfTheta * sinHalfPsi;
  oQuaternion.Z() = cosHalfPhi * cosHalfTheta * sinHalfPsi - sinHalfPhi * sinHalfTheta * cosHalfPsi;

  return oQuaternion;
}

Eigen::Matrix3f NNavigationUtilities::DcmFromQuaternion(const CQuaternion& korQuaternion)
{
  Eigen::Matrix3f oDcm;

  float fQ12 = korQuaternion.X() * korQuaternion.X();
  float fQ22 = korQuaternion.Y() * korQuaternion.Y();
  float fQ32 = korQuaternion.Z() * korQuaternion.Z();

  oDcm(0, 0) = 1.0F - 2.0F * (fQ22 + fQ32);
  oDcm(1, 1) = 1.0F - 2.0F * (fQ12 + fQ32);
  oDcm(2, 2) = 1.0F - 2.0F * (fQ12 + fQ22);

  float fTmp1 = korQuaternion.X() * korQuaternion.Y();
  float fTmp2 = korQuaternion.W() * korQuaternion.Z();

  oDcm(0, 1) = 2.0F * (fTmp1 - fTmp2);
  oDcm(1, 0) = 2.0F * (fTmp1 + fTmp2);

  fTmp1 = korQuaternion.X() * korQuaternion.Z();
  fTmp2 = korQuaternion.W() * korQuaternion.Y();

  oDcm(0, 2) = 2.0F * (fTmp1 + fTmp2);
  oDcm(2, 0) = 2.0F * (fTmp1 - fTmp2);

  fTmp1 = korQuaternion.Y() * korQuaternion.Z();
  fTmp2 = korQuaternion.W() * korQuaternion.X();

  oDcm(1, 2) = 2.0F * (fTmp1 - fTmp2);
  oDcm(2, 1) = 2.0F * (fTmp1 + fTmp2);

  return oDcm;
}

NNavigationUtilities::SEulerAngles NNavigationUtilities::EulerAnglesToEulerAngles312(const SEulerAngles& korEulerAngles)
{
  SEulerAngles oEulerAngles312;

  float fCosPhi = std::cos(korEulerAngles.fRoll_);
  float fSinPhi = std::sin(korEulerAngles.fRoll_);
  float fCosTheta = std::cos(korEulerAngles.fPitch_);
  float fSinTheta = std::sin(korEulerAngles.fPitch_);
  float fCosPsi = std::cos(korEulerAngles.fYaw_);
  float fSinPsi = std::sin(korEulerAngles.fYaw_);

  oEulerAngles312.fRoll_ = std::asin(fSinPhi * fCosTheta);
  oEulerAngles312.fPitch_ = std::atan2(fSinTheta, fCosPhi * fCosTheta);
  oEulerAngles312.fYaw_ = std::atan2(-fSinPhi * fSinTheta * fCosPsi + fCosPhi * fSinPsi, fSinPhi * fSinTheta * fSinPsi + fCosPhi * fCosPsi);

  return oEulerAngles312;
}
