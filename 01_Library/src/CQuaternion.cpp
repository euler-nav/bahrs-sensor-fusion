/// @file CQuaternion.cpp
/// @brief Implementation of the quaternion class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CQuaternion.h"


CQuaternion::CQuaternion()
{
  W() = 1.0F;
  X() = 0.0F;
  Y() = 0.0F;
  Z() = 0.0F;
}

CQuaternion::CQuaternion(const Eigen::Vector3f& oVector)
{
  W() = 0.0F;
  X() = oVector(0);
  Y() = oVector(1);
  Z() = oVector(2);
}

CQuaternion::CQuaternion(float fW, float fX, float fY, float fZ)
{
  W() = fW;
  X() = fX;
  Y() = fY;
  Z() = fZ;
}

CQuaternion& CQuaternion::operator+=(const CQuaternion& korRight)
{
  oVector_ += korRight.oVector_;
  return (*this);
}

CQuaternion CQuaternion::operator+(const CQuaternion& korRight) const
{
  CQuaternion oSum = (*this);
  return (oSum += korRight);
}

CQuaternion& CQuaternion::operator-=(const CQuaternion& korRight)
{
  oVector_ -= korRight.oVector_;
  return (*this);
}

CQuaternion CQuaternion::operator-(const CQuaternion& korRight) const
{
  CQuaternion oDiff = (*this);
  return (oDiff -= korRight);
}

CQuaternion CQuaternion::operator*(const CQuaternion& korRight) const
{
  CQuaternion oProduct;

  oProduct.W() = W() * korRight.W() - X() * korRight.X() - Y() * korRight.Y() - Z() * korRight.Z();
  oProduct.X() = W() * korRight.X() + korRight.W() * X() + Y() * korRight.Z() - Z() * korRight.Y();
  oProduct.Y() = W() * korRight.Y() + korRight.W() * Y() - X() * korRight.Z() + Z() * korRight.X();
  oProduct.Z() = W() * korRight.Z() + korRight.W() * Z() + X() * korRight.Y() - Y() * korRight.X();

  return oProduct;
}

CQuaternion& CQuaternion::operator*=(float fScalar)
{
  oVector_ *= fScalar;
  return (*this);
}

CQuaternion CQuaternion::operator*(float fScalar) const
{
  CQuaternion oScaledQuaternion = (*this);
  return (oScaledQuaternion *= fScalar);
}

CQuaternion& CQuaternion::operator*=(double dScalar)
{
  oVector_ *= static_cast<float>(dScalar);
  return (*this);
}

CQuaternion CQuaternion::operator*(double dScalar) const
{
  CQuaternion oScaledQuaternion = (*this);
  return (oScaledQuaternion *= static_cast<float>(dScalar));
}

float& CQuaternion::W()
{
  return oVector_(0);
}

float CQuaternion::W() const
{
  return oVector_(0);
}

float& CQuaternion::X()
{
  return oVector_(1);
}

float CQuaternion::X() const
{
  return oVector_(1);
}

float& CQuaternion::Y()
{
  return oVector_(2);
}

float CQuaternion::Y() const
{
  return oVector_(2);
}

float& CQuaternion::Z()
{
  return oVector_(3);
}

float CQuaternion::Z() const
{
  return oVector_(3);
}

void CQuaternion::Normalize()
{
  oVector_.normalize();
}

CQuaternion operator*(float fScalar, const CQuaternion& oRight)
{
  return oRight * fScalar;
}

CQuaternion operator*(double dScalar, const CQuaternion& oRight)
{
  return oRight * dScalar;
}
