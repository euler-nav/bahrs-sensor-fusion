/// @file CQuaternionUT.cpp
/// @brief Unit tests for the quaternion class.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "CQuaternion.h"

class CQuaternionAccessor
{
public:
  static Eigen::Vector4f& GetVector(CQuaternion& oQuaternion)
  {
    return oQuaternion.oVector_;
  }

private:

protected:

};

TEST(CQuaternion, DefaultConstructor)
{
  CQuaternion oQuaternion;
  Eigen::Vector4f& oVector = CQuaternionAccessor::GetVector(oQuaternion);

  EXPECT_EQ(oVector(0), 1.0F);
  EXPECT_EQ(oVector(1), 0.0F);
  EXPECT_EQ(oVector(2), 0.0F);
  EXPECT_EQ(oVector(3), 0.0F);
}

TEST(CQuaternion, ConstructorFromVector)
{
  Eigen::Vector3f oVector1(2.0F, -3.0F, -3.0F);
  CQuaternion oQuaternion(oVector1);
  Eigen::Vector4f& orVector = CQuaternionAccessor::GetVector(oQuaternion);

  EXPECT_EQ(orVector(0), 0.0F);
  EXPECT_EQ(orVector(1), oVector1(0));
  EXPECT_EQ(orVector(2), oVector1(1));
  EXPECT_EQ(orVector(3), oVector1(2));
}

TEST(CQuaternion, ConstructorFromFourValues)
{
  float afValues[4] = {-2.0F, 4.0F, 5.0F, -4.0F};
  CQuaternion oQuaternion(afValues[0], afValues[1], afValues[2], afValues[3]);
  Eigen::Vector4f& orVector = CQuaternionAccessor::GetVector(oQuaternion);

  EXPECT_EQ(orVector(0), afValues[0]);
  EXPECT_EQ(orVector(1), afValues[1]);
  EXPECT_EQ(orVector(2), afValues[2]);
  EXPECT_EQ(orVector(3), afValues[3]);
}

TEST(CQuaternion, ElementMutators)
{
  CQuaternion oQuaternion;
  float fValue = 100.0F;

  oQuaternion.W() = fValue;

  Eigen::Vector4f& orVector = CQuaternionAccessor::GetVector(oQuaternion);

  EXPECT_EQ(orVector(0), fValue);
  EXPECT_EQ(orVector(1), 0.0F);
  EXPECT_EQ(orVector(2), 0.0F);
  EXPECT_EQ(orVector(3), 0.0F);

  oQuaternion = CQuaternion();
  oQuaternion.X() = fValue;

  EXPECT_EQ(orVector(0), 1.0F);
  EXPECT_EQ(orVector(1), fValue);
  EXPECT_EQ(orVector(2), 0.0F);
  EXPECT_EQ(orVector(3), 0.0F);

  oQuaternion = CQuaternion();
  oQuaternion.Y() = fValue;

  EXPECT_EQ(orVector(0), 1.0F);
  EXPECT_EQ(orVector(1), 0.0F);
  EXPECT_EQ(orVector(2), fValue);
  EXPECT_EQ(orVector(3), 0.0F);

  oQuaternion = CQuaternion();
  oQuaternion.Z() = fValue;

  EXPECT_EQ(orVector(0), 1.0F);
  EXPECT_EQ(orVector(1), 0.0F);
  EXPECT_EQ(orVector(2), 0.0F);
  EXPECT_EQ(orVector(3), fValue);
}

TEST(CQuaternion, ElementAccessors)
{
  float afValues[4] = { -2.0F, 4.0F, 5.0F, -4.0F };
  CQuaternion oQuaternion(afValues[0], afValues[1], afValues[2], afValues[3]);

  EXPECT_EQ(oQuaternion.W(), afValues[0]);
  EXPECT_EQ(oQuaternion.X(), afValues[1]);
  EXPECT_EQ(oQuaternion.Y(), afValues[2]);
  EXPECT_EQ(oQuaternion.Z(), afValues[3]);
}

TEST(CQuaternion, ElementConstAccessors)
{
  float afValues[4] = { -2.0F, 4.0F, 5.0F, -4.0F };
  const CQuaternion oQuaternion(afValues[0], afValues[1], afValues[2], afValues[3]);

  EXPECT_EQ(oQuaternion.W(), afValues[0]);
  EXPECT_EQ(oQuaternion.X(), afValues[1]);
  EXPECT_EQ(oQuaternion.Y(), afValues[2]);
  EXPECT_EQ(oQuaternion.Z(), afValues[3]);
}

TEST(CQuaternion, OperatorPlus)
{
  CQuaternion oQuaternion1(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternion2(-1.0F, 2.0F, 4.0F, -2.0F);
  CQuaternion oQuaternionSumRef(-3.0F, 6.0F, 9.0F, -6.0F);
  CQuaternion oQuaternionSum = oQuaternion1 + oQuaternion2;

  EXPECT_EQ(oQuaternionSumRef.W(), oQuaternionSum.W());
  EXPECT_EQ(oQuaternionSumRef.X(), oQuaternionSum.X());
  EXPECT_EQ(oQuaternionSumRef.Y(), oQuaternionSum.Y());
  EXPECT_EQ(oQuaternionSumRef.Z(), oQuaternionSum.Z());
}

TEST(CQuaternion, OperatorPlusEqual)
{
  CQuaternion oQuaternion1(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternion2(-1.0F, 2.0F, 4.0F, -2.0F);
  CQuaternion oQuaternionSumRef(-3.0F, 6.0F, 9.0F, -6.0F);

  oQuaternion1 += oQuaternion2;

  EXPECT_EQ(oQuaternionSumRef.W(), oQuaternion1.W());
  EXPECT_EQ(oQuaternionSumRef.X(), oQuaternion1.X());
  EXPECT_EQ(oQuaternionSumRef.Y(), oQuaternion1.Y());
  EXPECT_EQ(oQuaternionSumRef.Z(), oQuaternion1.Z());
}

TEST(CQuaternion, OperatorMinus)
{
  CQuaternion oQuaternion1(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternion2(-1.0F, 2.0F, 4.0F, -2.0F);
  CQuaternion oQuaternionSumRef(-1.0F, 2.0F, 1.0F, -2.0F);
  CQuaternion oQuaternionSum = oQuaternion1 - oQuaternion2;

  EXPECT_EQ(oQuaternionSumRef.W(), oQuaternionSum.W());
  EXPECT_EQ(oQuaternionSumRef.X(), oQuaternionSum.X());
  EXPECT_EQ(oQuaternionSumRef.Y(), oQuaternionSum.Y());
  EXPECT_EQ(oQuaternionSumRef.Z(), oQuaternionSum.Z());
}

TEST(CQuaternion, OperatorMinusEqual)
{
  CQuaternion oQuaternion1(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternion2(-1.0F, 2.0F, 4.0F, -2.0F);
  CQuaternion oQuaternionSumRef(-1.0F, 2.0F, 1.0F, -2.0F);

  oQuaternion1 -= oQuaternion2;

  EXPECT_EQ(oQuaternionSumRef.W(), oQuaternion1.W());
  EXPECT_EQ(oQuaternionSumRef.X(), oQuaternion1.X());
  EXPECT_EQ(oQuaternionSumRef.Y(), oQuaternion1.Y());
  EXPECT_EQ(oQuaternionSumRef.Z(), oQuaternion1.Z());
}

TEST(CQuaternion, OperatorMultQuaternion)
{
  CQuaternion oQuaternion1(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternion2(-1.0F, 2.0F, 4.0F, -2.0F);
  CQuaternion oQuaternionProductRef(-34.0F, -2.0F, -13.0F, 14.0F);
  CQuaternion oQuaternionProduct = oQuaternion1 * oQuaternion2;

  EXPECT_EQ(oQuaternionProductRef.W(), oQuaternionProduct.W());
  EXPECT_EQ(oQuaternionProductRef.X(), oQuaternionProduct.X());
  EXPECT_EQ(oQuaternionProductRef.Y(), oQuaternionProduct.Y());
  EXPECT_EQ(oQuaternionProductRef.Z(), oQuaternionProduct.Z());
}

TEST(CQuaternion, OperatorMultEqualFloat)
{
  CQuaternion oQuaternion(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternionRef(6.0F, -12.0F, -15.0F, 12.0F);

  oQuaternion *= (-3.0F);

  EXPECT_EQ(oQuaternionRef.W(), oQuaternion.W());
  EXPECT_EQ(oQuaternionRef.X(), oQuaternion.X());
  EXPECT_EQ(oQuaternionRef.Y(), oQuaternion.Y());
  EXPECT_EQ(oQuaternionRef.Z(), oQuaternion.Z());
}

TEST(CQuaternion, OperatorMultFloat)
{
  CQuaternion oQuaternion1(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternion2;
  CQuaternion oQuaternionRef(6.0F, -12.0F, -15.0F, 12.0F);

  oQuaternion2 = oQuaternion1 * (-3.0F);

  EXPECT_EQ(oQuaternionRef.W(), oQuaternion2.W());
  EXPECT_EQ(oQuaternionRef.X(), oQuaternion2.X());
  EXPECT_EQ(oQuaternionRef.Y(), oQuaternion2.Y());
  EXPECT_EQ(oQuaternionRef.Z(), oQuaternion2.Z());
}

TEST(CQuaternion, OperatorMultEqualDouble)
{
  CQuaternion oQuaternion(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternionRef(6.0F, -12.0F, -15.0F, 12.0F);

  oQuaternion *= (-3.0);

  EXPECT_EQ(oQuaternionRef.W(), oQuaternion.W());
  EXPECT_EQ(oQuaternionRef.X(), oQuaternion.X());
  EXPECT_EQ(oQuaternionRef.Y(), oQuaternion.Y());
  EXPECT_EQ(oQuaternionRef.Z(), oQuaternion.Z());
}

TEST(CQuaternion, OperatorMultDouble)
{
  CQuaternion oQuaternion1(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternion2;
  CQuaternion oQuaternionRef(6.0F, -12.0F, -15.0F, 12.0F);

  oQuaternion2 = oQuaternion1 * (-3.0);

  EXPECT_EQ(oQuaternionRef.W(), oQuaternion2.W());
  EXPECT_EQ(oQuaternionRef.X(), oQuaternion2.X());
  EXPECT_EQ(oQuaternionRef.Y(), oQuaternion2.Y());
  EXPECT_EQ(oQuaternionRef.Z(), oQuaternion2.Z());
}

TEST(CQuaternion, OperatorFloatMult)
{
  CQuaternion oQuaternion1(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternion2;
  CQuaternion oQuaternionRef(6.0F, -12.0F, -15.0F, 12.0F);

  oQuaternion2 = (-3.0F) * oQuaternion1;

  EXPECT_EQ(oQuaternionRef.W(), oQuaternion2.W());
  EXPECT_EQ(oQuaternionRef.X(), oQuaternion2.X());
  EXPECT_EQ(oQuaternionRef.Y(), oQuaternion2.Y());
  EXPECT_EQ(oQuaternionRef.Z(), oQuaternion2.Z());
}

TEST(CQuaternion, OperatorDoubleMult)
{
  CQuaternion oQuaternion1(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternion2;
  CQuaternion oQuaternionRef(6.0F, -12.0F, -15.0F, 12.0F);

  oQuaternion2 = (-3.0) * oQuaternion1;

  EXPECT_EQ(oQuaternionRef.W(), oQuaternion2.W());
  EXPECT_EQ(oQuaternionRef.X(), oQuaternion2.X());
  EXPECT_EQ(oQuaternionRef.Y(), oQuaternion2.Y());
  EXPECT_EQ(oQuaternionRef.Z(), oQuaternion2.Z());
}

TEST(CQuaternion, Normalize)
{
  CQuaternion oQuaternion(-2.0F, 4.0F, 5.0F, -4.0F);
  CQuaternion oQuaternionNormalized(-0.256073759865792F, 0.512147519731584F, 0.640184399664480F, -0.512147519731584F);

  oQuaternion.Normalize();

  EXPECT_FLOAT_EQ(oQuaternionNormalized.W(), oQuaternion.W());
  EXPECT_FLOAT_EQ(oQuaternionNormalized.X(), oQuaternion.X());
  EXPECT_FLOAT_EQ(oQuaternionNormalized.Y(), oQuaternion.Y());
  EXPECT_FLOAT_EQ(oQuaternionNormalized.Z(), oQuaternion.Z());
}
