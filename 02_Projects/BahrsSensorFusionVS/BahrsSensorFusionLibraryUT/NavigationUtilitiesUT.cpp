/// @file NavigationUtilitiesUT.cpp
/// @brief Unit tests for the navigation utilities.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "NavigationUtilities.h"
#include "CBlockMatrixMap.h"
#include "CMathConstants.h"

TEST(NNavigationUtilities, HeightFromPressure)
{
  constexpr int kiTestCount = 4;
  float fPressure[kiTestCount] = { 1.01325e5F, 113931.170F, 89876.277F, 41105.249F };
  float fReferenceHeight[kiTestCount] = { 0.0F, -1000.0F, 1000.0F, 7000.0F };

  for (int iTestIndex = 0; iTestIndex < kiTestCount; ++iTestIndex)
  {
    float fHeight = NNavigationUtilities::HeightFromPressure(fPressure[iTestIndex]);
    EXPECT_NEAR(fReferenceHeight[iTestIndex], fHeight, 0.01F);
  }

  EXPECT_TRUE(isnan(NNavigationUtilities::HeightFromPressure(127780.0F)));
  EXPECT_TRUE(isnan(NNavigationUtilities::HeightFromPressure(22700.0F)));
  EXPECT_TRUE(isnan(NNavigationUtilities::HeightFromPressure(12700.0F)));
  EXPECT_TRUE(isnan(NNavigationUtilities::HeightFromPressure(130000.0F)));
  EXPECT_TRUE(isnan(NNavigationUtilities::HeightFromPressure(-12700.0F)));
  EXPECT_TRUE(isnan(NNavigationUtilities::HeightFromPressure(-130000.0F)));
}

TEST(NNavigationUtilities, PartialDerivativeHeightWrtPressure)
{
  constexpr int kiTestCount = 4;
  float fPressure[kiTestCount] = { 1.01325e5F, 113931.170F, 89876.277F, 41105.249F };
  float fReferenceDerivative[kiTestCount] = { -0.083242138F, -0.075678055F, -0.091758034F, -0.17320871F };

  for (int iTestIndex = 0; iTestIndex < kiTestCount; ++iTestIndex)
  {
    float fDerivative = NNavigationUtilities::PartialDerivativeHeightWrtPressure(fPressure[iTestIndex]);
    EXPECT_FLOAT_EQ(fReferenceDerivative[iTestIndex], fDerivative);
  }

  EXPECT_TRUE(isnan(NNavigationUtilities::PartialDerivativeHeightWrtPressure(127780.0F)));
  EXPECT_TRUE(isnan(NNavigationUtilities::PartialDerivativeHeightWrtPressure(22700.0F)));
  EXPECT_TRUE(isnan(NNavigationUtilities::PartialDerivativeHeightWrtPressure(12700.0F)));
  EXPECT_TRUE(isnan(NNavigationUtilities::PartialDerivativeHeightWrtPressure(130000.0F)));
  EXPECT_TRUE(isnan(NNavigationUtilities::PartialDerivativeHeightWrtPressure(-12700.0F)));
  EXPECT_TRUE(isnan(NNavigationUtilities::PartialDerivativeHeightWrtPressure(-130000.0F)));
}

TEST(NNavigationUtilities, EulerFromSpecificForce)
{
  constexpr int kiTestCount = 7;
  float fRollRef[kiTestCount] = { -3.1415926F, 0.0F, 1.0471975F, -1.0471975F, 0.0F, 0.0F, 1.0471975F };
  float fPitchRef[kiTestCount] = { 0.0F, 0.0F, 0.0F, 0.0F, 1.0471975F, -1.0471975F, 1.0471975F };
  constexpr float kfGravity = 9.8F;
  Eigen::Vector3f aoSpecificForce[kiTestCount] = { { 0.0F, 0.0F, kfGravity },
                                                   { 0.0F, 0.0F, -kfGravity },
                                                   { 0.0F, -8.4870489F, -4.9F },
                                                   { 0.0F, 8.4870489F, -4.9F },
                                                   { 8.4870489F, 0.0F, -4.9F },
                                                   { -8.4870489F, 0.0F, -4.9F },
                                                   { 8.4870489F, -4.2435244F, -2.45F} };

  for (int iTestIndex = 0; iTestIndex < kiTestCount; ++iTestIndex)
  {
    float fRoll, fPitch;
    NNavigationUtilities::EulerFromSpecificForce(aoSpecificForce[iTestIndex], fRoll, fPitch);

    EXPECT_FLOAT_EQ(fRoll, fRollRef[iTestIndex]);
    EXPECT_FLOAT_EQ(fPitch, fPitchRef[iTestIndex]);
  }
}

TEST(NNavigationUtilities, QuaternionFromEuler)
{
  constexpr int kiTestCount = 5;
  constexpr float kfPi = 3.1415926F;
  float afRoll[kiTestCount] =  { 0.0F, kfPi / 3.0F, 0.0F,        0.0F,        -kfPi / 3.0F };
  float afPitch[kiTestCount] = { 0.0F, 0.0F,        kfPi / 3.0F, 0.0F,        kfPi / 3.0F  };
  float afYaw[kiTestCount] =   { 0.0F, 0.0F,        0.0F,        kfPi / 3.0F, -kfPi / 3.0F };

  CQuaternion aoQuaternionRef[kiTestCount] = { CQuaternion(1.0F, 0.0F, 0.0F, 0.0F),
                                               CQuaternion(0.866025403F, 0.5F, 0.0F, 0.0F),
                                               CQuaternion(0.866025403F, 0.0F, 0.5F, 0.0F),
                                               CQuaternion(0.866025403F, 0.0F, 0.0F, 0.5F),
                                               CQuaternion(0.774519052F, -0.15849364F, 0.59150635F, -0.15849364F) };

  for (int iTestIndex = 0; iTestIndex < kiTestCount; ++iTestIndex)
  {
    CQuaternion oQuaternion = NNavigationUtilities::QuaternionFromEuler(afRoll[iTestIndex], afPitch[iTestIndex], afYaw[iTestIndex]);

    EXPECT_FLOAT_EQ(oQuaternion.W(), aoQuaternionRef[iTestIndex].W());
    EXPECT_FLOAT_EQ(oQuaternion.X(), aoQuaternionRef[iTestIndex].X());
    EXPECT_FLOAT_EQ(oQuaternion.Y(), aoQuaternionRef[iTestIndex].Y());
    EXPECT_FLOAT_EQ(oQuaternion.Z(), aoQuaternionRef[iTestIndex].Z());
  }
}


template<typename tType, int iRowsLeft, int iColsLeft, int iColsRight>
void testMatrixProductBlockLeft(const Eigen::Matrix<tType, iRowsLeft, iColsLeft>& korLeft,
                                const Eigen::Matrix<tType, iColsLeft, iColsRight>& korRight,
                                const CBlockMatrixMap& korBlockMap)
{
  Eigen::Matrix<tType, iRowsLeft, iColsRight> oProductRef = korLeft * korRight;
  Eigen::Matrix<tType, iRowsLeft, iColsRight> oProduct = \
    MatrixProductBlockLeft<float, iRowsLeft, iColsLeft, iColsRight>(korLeft, korRight, korBlockMap);

  for (int iRow = 0; iRow < oProduct.rows(); ++iRow)
  {
    for (int iCol = 0; iCol < oProduct.cols(); ++iCol)
    {
      EXPECT_FLOAT_EQ(oProduct(iRow, iCol), oProductRef(iRow, iCol));
    }
  }
}

TEST(NNavigationUtilities, MatrixProductBlockLeft)
{
  //
  // Test case 1
  //

  Eigen::Matrix4f oLeft;
  Eigen::Matrix4f oRight;

  oLeft << 1.0, 2.0, 0.0, 0.0,
           5.0, 6.0, 0.0, 0.0,
           0.0, 0.0, -3.0, 4.0,
           0.0, 0.0, 1.0, -5.0;

  oRight.setRandom();

  std::initializer_list<int> oBlockStartRowIndices = { 0, 2 };
  std::initializer_list<int> oBlockStartColumnIndices = { 0, 2 };
  std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap = { {false, true},
                                                                         {true, false} };

  CBlockMatrixMap oBlockMap(oBlockStartRowIndices, oBlockStartColumnIndices, oIsZeroBlockMap);

  testMatrixProductBlockLeft<float, oLeft.rows(), oLeft.cols(), oRight.cols()>(oLeft, oRight, oBlockMap);

  //
  // Test case 2
  //

  Eigen::Matrix4f oLeft1;
  Eigen::Matrix4f oRight1;

  oLeft1 << 1.0, 0.0, 0.0, 0.0,
            0.0, 6.0, 1.0, 0.0,
            0.0, -1.0, -3.0, 0.0,
            0.0, 0.0, 0.0, -5.0;

  oRight1.setRandom();

  std::initializer_list<int> oBlockStartRowIndices1 = { 0, 1, 3 };
  std::initializer_list<int> oBlockStartColumnIndices1 = { 0, 1, 3 };
  std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap1 = { {false, true, true},
                                                                          {true, false, true},
                                                                          {true, true, false} };

  CBlockMatrixMap oBlockMap1(oBlockStartRowIndices1, oBlockStartColumnIndices1, oIsZeroBlockMap1);

  testMatrixProductBlockLeft<float, oLeft1.rows(), oLeft1.cols(), oRight1.cols()>(oLeft1, oRight1, oBlockMap1);

  //
  // Test case 3
  //

  Eigen::Matrix<float, 6, 4> oLeft2;
  Eigen::Matrix<float, 4, 8> oRight2;

  oLeft2 << 0.0, 0.0, 0.0, -5.0,
            0.0, 0.0, 1.0, 9.0,
            0.0, -1.0, 0.0, 0.0,
            2.0, 0.0, 0.0, 0.0,
            3.0, 3.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0;

  oRight2.setRandom();

  std::initializer_list<int> oBlockStartRowIndices2 = { 0, 2 };
  std::initializer_list<int> oBlockStartColumnIndices2 = { 0, 2 };
  std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap2 = { {true, false},
                                                                          {false, true} };

  CBlockMatrixMap oBlockMap2(oBlockStartRowIndices2, oBlockStartColumnIndices2, oIsZeroBlockMap2);

  testMatrixProductBlockLeft<float, oLeft2.rows(), oLeft2.cols(), oRight2.cols()>(oLeft2, oRight2, oBlockMap2);

  //
  // Test case 4
  //

  Eigen::Matrix<float, 4, 6> oLeft3;
  Eigen::Matrix<float, 6, 8> oRight3;

  oLeft3 << 0.0, 0.0, 0.0, -5.0, 0.0, 0.0,
            1.0, 9.0, 0.0, -1.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 3.0, 3.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0;

  oRight3.setRandom();

  std::initializer_list<int> oBlockStartRowIndices3 = { 0, 1, 2 };
  std::initializer_list<int> oBlockStartColumnIndices3 = { 0, 2, 3 };
  std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap3 = { {true, true, false},
                                                                          {false, true, false},
                                                                          {true, true, false} };

  CBlockMatrixMap oBlockMap3(oBlockStartRowIndices3, oBlockStartColumnIndices3, oIsZeroBlockMap3);

  testMatrixProductBlockLeft<float, oLeft3.rows(), oLeft3.cols(), oRight3.cols()>(oLeft3, oRight3, oBlockMap3);
}

template<typename tType, int iRowsLeft, int iColsLeft, int iColsRight>
void testMatrixProductBlockRight(const Eigen::Matrix<tType, iRowsLeft, iColsLeft>& korLeft,
                                 const Eigen::Matrix<tType, iColsLeft, iColsRight>& korRight,
                                 const CBlockMatrixMap& korBlockMap)
{
  Eigen::Matrix<tType, iRowsLeft, iColsRight> oProductRef = korLeft * korRight;
  Eigen::Matrix<tType, iRowsLeft, iColsRight> oProduct = \
    MatrixProductBlockRight<float, iRowsLeft, iColsLeft, iColsRight>(korLeft, korRight, korBlockMap);

  for (int iRow = 0; iRow < oProduct.rows(); ++iRow)
  {
    for (int iCol = 0; iCol < oProduct.cols(); ++iCol)
    {
      EXPECT_FLOAT_EQ(oProduct(iRow, iCol), oProductRef(iRow, iCol));
    }
  }
}

TEST(NNavigationUtilities, MatrixProductBlockRight)
{
  //
  // Test case 1
  //

  Eigen::Matrix4f oLeft;
  Eigen::Matrix4f oRight;

  oRight << 1.0, 2.0, 0.0, 0.0,
            5.0, 6.0, 0.0, 0.0,
            0.0, 0.0, -3.0, 4.0,
            0.0, 0.0, 1.0, -5.0;

  oLeft.setRandom();

  std::initializer_list<int> oBlockStartRowIndices = { 0, 2 };
  std::initializer_list<int> oBlockStartColumnIndices = { 0, 2 };
  std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap = { {false, true},
                                                                         {true, false} };

  CBlockMatrixMap oBlockMap(oBlockStartRowIndices, oBlockStartColumnIndices, oIsZeroBlockMap);

  testMatrixProductBlockRight<float, oLeft.rows(), oLeft.cols(), oRight.cols()>(oLeft, oRight, oBlockMap);

  //
  // Test case 2
  //

  Eigen::Matrix4f oLeft1;
  Eigen::Matrix4f oRight1;

  oRight1 << 1.0, 0.0, 0.0, 0.0,
             0.0, 6.0, 1.0, 0.0,
             0.0, -1.0, -3.0, 0.0,
             0.0, 0.0, 0.0, -5.0;

  oLeft1.setRandom();

  std::initializer_list<int> oBlockStartRowIndices1 = { 0, 1, 3 };
  std::initializer_list<int> oBlockStartColumnIndices1 = { 0, 1, 3 };
  std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap1 = { {false, true, true},
                                                                          {true, false, true},
                                                                          {true, true, false} };

  CBlockMatrixMap oBlockMap1(oBlockStartRowIndices1, oBlockStartColumnIndices1, oIsZeroBlockMap1);

  testMatrixProductBlockRight<float, oLeft1.rows(), oLeft1.cols(), oRight1.cols()>(oLeft1, oRight1, oBlockMap1);

  //
  // Test case 3
  //

  Eigen::Matrix<float, 8, 6> oLeft2;
  Eigen::Matrix<float, 6, 4> oRight2;

  oRight2 << 0.0, 0.0, 0.0, -5.0,
             0.0, 0.0, 1.0, 9.0,
             0.0, -1.0, 0.0, 0.0,
             2.0, 0.0, 0.0, 0.0,
             3.0, 3.0, 0.0, 0.0,
             0.0, 0.0, 0.0, 0.0;

  oLeft2.setRandom();

  std::initializer_list<int> oBlockStartRowIndices2 = { 0, 2 };
  std::initializer_list<int> oBlockStartColumnIndices2 = { 0, 2 };
  std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap2 = { {true, false},
                                                                          {false, true} };

  CBlockMatrixMap oBlockMap2(oBlockStartRowIndices2, oBlockStartColumnIndices2, oIsZeroBlockMap2);

  testMatrixProductBlockRight<float, oLeft2.rows(), oLeft2.cols(), oRight2.cols()>(oLeft2, oRight2, oBlockMap2);

  //
  // Test case 4
  //

  Eigen::Matrix<float, 3, 4> oLeft3;
  Eigen::Matrix<float, 4, 6> oRight3;

  oRight3 << 0.0, 0.0, 0.0, -5.0, 0.0, 0.0,
             1.0, 9.0, 0.0, -1.0, 0.0, 0.0,
             0.0, 0.0, 0.0, 0.0, 3.0, 3.0,
             0.0, 0.0, 0.0, 0.0, 0.0, 0.0;

  oLeft3.setRandom();

  std::initializer_list<int> oBlockStartRowIndices3 = { 0, 1, 2 };
  std::initializer_list<int> oBlockStartColumnIndices3 = { 0, 2, 3 };
  std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap3 = { {true, true, false},
                                                                          {false, true, false},
                                                                          {true, true, false} };

  CBlockMatrixMap oBlockMap3(oBlockStartRowIndices3, oBlockStartColumnIndices3, oIsZeroBlockMap3);

  testMatrixProductBlockRight<float, oLeft3.rows(), oLeft3.cols(), oRight3.cols()>(oLeft3, oRight3, oBlockMap3);
}

TEST(NNavigationUtilities, DcmFromQuaternion)
{
  constexpr int kiTestCount = 4;
  CQuaternion aoTestQuaternions[kiTestCount] { CQuaternion(),
                                               CQuaternion(0.359611031F, 0.50819027F, -0.068283969F, 0.77958953F),
                                               CQuaternion(0.43301270F, -0.75F, 0.25F, 0.43301270F),
                                               CQuaternion(0.19134171F, -0.80010314F, -0.33141357F, -0.46193976F) };
  
  Eigen::Matrix3f aoDcmRef[kiTestCount]{ Eigen::Matrix3f({ { 1.0F, 0.0F, 0.0F },
                                                           { 0.0F, 1.0F, 0.0F },
                                                           { 0.0F, 0.0F, 1.0F } }),

                                          Eigen::Matrix3f({ { -0.22484509F, -0.63010049F, 0.74324831F },
                                                            { 0.49129549F, -0.73203441F, -0.47196859F },
                                                            { 0.84147098F, 0.25903472F, 0.47415988F } }),

                                          Eigen::Matrix3f({ { 0.5F, -0.75F, -0.43301270F },
                                                            { 0.0F, -0.5F, 0.86602540F },
                                                            { -0.86602540F, -0.43301270F, -0.25 } }),

                                          Eigen::Matrix3f({ { 0.35355339F, 0.70710678F, 0.61237243F },
                                                            { 0.35355339F, -0.70710678F, 0.61237243F },
                                                            { 0.86602540F, 0.0F, -0.5F } }) };

  for (int iTestIndex = 0; iTestIndex < kiTestCount; ++iTestIndex)
  {
    Eigen::Matrix3f oDcm = NNavigationUtilities::DcmFromQuaternion(aoTestQuaternions[iTestIndex]);

    for (int iRow = 0; iRow < 3; ++iRow)
    {
      for (int iCol = 0; iCol < 3; ++iCol)
      {
        EXPECT_FLOAT_EQ(oDcm(iRow, iCol), aoDcmRef[iTestIndex](iRow, iCol));
      }
    }
  }
}

/// ## Test design
///
/// The template NNavigationUtilities::DiffOfUnsigned is verified with the unsigned
/// types uint8_t, uint16_t, uint32_t, and uint64_t. The tests shall cover cases when
/// difference between the inputs is positive, negative, and zero. The tests shall
/// verify that the function asserts if int32_t overflow is encountered.
TEST(NNavigationUtilities, DiffOfUnsigned)
{
  //
  // Normal cases
  //
  {
    uint8_t uTime1 = 13U, uTime2 = 10U;
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime2), 3);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime1), -3);

    uTime1 = 125U, uTime2 = 254U;
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime2), -129);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime1), 129);

    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime1), 0);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime2), 0);
  }

  {
    uint16_t uTime1 = 32001U, uTime2 = 20U;
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime2), 31981);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime1), -31981);

    uTime1 = 1240U, uTime2 = 17900U;
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime2), -16660);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime1), 16660);

    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime1), 0);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime2), 0);
  }

  {
    uint32_t uTime1 = 560789U, uTime2 = 4010001U;
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime2), -3449212);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime1), 3449212);

    uTime1 = 408000589U, uTime2 = 1678546324U;
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime2), -1270545735);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime1), 1270545735);

    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime1), 0);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime2), 0);
  }

  {
    uint64_t uTime1 = 560789U, uTime2 = 4010001U;
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime2), -3449212);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime1), 3449212);

    uTime1 = 2000000000U, uTime2 = 0U;
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime2), 2000000000);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime1), -2000000000);

    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime1), 0);
    EXPECT_EQ(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime2), 0);
  }

  //
  // Death tests: int32_t overflow
  //
  {
    uint32_t uTime1 = 16789U, uTime2 = 3567987000U;
    EXPECT_DEBUG_DEATH(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime2), "");
    EXPECT_DEBUG_DEATH(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime1), "");
  }

  {
    uint64_t uTime1 = 1698789000U, uTime2 = 50000000000U;
    EXPECT_DEBUG_DEATH(NNavigationUtilities::DiffOfUnsigned(uTime1, uTime2), "");
    EXPECT_DEBUG_DEATH(NNavigationUtilities::DiffOfUnsigned(uTime2, uTime1), "");
  }
}

/// ## Test design
///
/// ### Test inputs
/// The following roll, pitch, and yaw triples shall be tested:
/// -# (0, 0, 0)
/// -# (pi/2, 0, 0)
/// -# (-pi/2, 0, 0)
/// -# (pi/3, pi/6, pi/4)
/// -# (-pi/3, -pi/6, -pi/4)
/// -# (pi, pi/4, 2 * pi/3)
/// -# (pi/3, pi/2, -pi/6)
/// -# (-pi/4, -pi/2, -3 * pi/4)
/// -# (-2 * pi/3, pi/2, -pi)
/// -# (5 * pi/4, -pi/2, -4 * pi/3)
///
/// ### Expected results
/// -# (0, 0, 0)
/// -# (pi/2, 0, 0)
/// -# (-pi/2, 0, 0)
/// -# (0.848062, 0.857072, 0.071674)
/// -# (-0.848062, -0.857072, -1.499123)
/// -# (0.0, 2.356194, -1.047198)
/// -# (0.0, 1.570796, -1.570796)
/// -# (0.0, -1.570796, -3.141593)
/// -# (0.0, 1.570796, -1.047198)
/// -# (0.0, -1.570796, -0.261799)
TEST(NNavigationUtilities, EulerAnglesToEulerAngles312)
{
  using SEulerAngles = NNavigationUtilities::SEulerAngles;
  using CMathConstants = NNavigationUtilities::CMathConstants;

  const std::vector<SEulerAngles>
    koTestInputs{ SEulerAngles{ 0.0F, 0.0F, 0.0F },
                  SEulerAngles{ CMathConstants::skfHalfPi_, 0.0F, 0.0F },
                  SEulerAngles{ -CMathConstants::skfHalfPi_, 0.0F, 0.0F },
                  SEulerAngles{ CMathConstants::skfPi_ / 3.0F, CMathConstants::skfPi_ / 6.0F, CMathConstants::skfPi_ / 4.0F },
                  SEulerAngles{ -CMathConstants::skfPi_ / 3.0F, -CMathConstants::skfPi_ / 6.0F, -CMathConstants::skfPi_ / 4.0F },
                  SEulerAngles{ CMathConstants::skfPi_, CMathConstants::skfPi_ / 4.0F, CMathConstants::skfTwoPi_ / 3.0F },
                  SEulerAngles{ CMathConstants::skfPi_ / 3.0F, CMathConstants::skfHalfPi_, -CMathConstants::skfPi_ / 6.0F },
                  SEulerAngles{ -CMathConstants::skfPi_ / 4.0F, -CMathConstants::skfHalfPi_, -3.0F * CMathConstants::skfPi_ / 4.0F },
                  SEulerAngles{ -CMathConstants::skfTwoPi_ / 3.0F, CMathConstants::skfHalfPi_, -CMathConstants::skfPi_ },
                  SEulerAngles{ 5.0F * CMathConstants::skfPi_ / 4.0F, -CMathConstants::skfHalfPi_, -4.0F * CMathConstants::skfPi_ / 3.0F } };

  const std::vector<SEulerAngles>
    koExpectedResults{ SEulerAngles{ 0.0F, 0.0F, 0.0F },
                       SEulerAngles{ CMathConstants::skfHalfPi_, 0.0F, 0.0F },
                       SEulerAngles{ -CMathConstants::skfHalfPi_, 0.0F, 0.0F },
                       SEulerAngles{ 0.848062F, 0.857072F, 0.071674F },
                       SEulerAngles{ -0.848062F, -0.857072F, -1.499123F },
                       SEulerAngles{ 0.0F, 2.356194F, -1.047198F },
                       SEulerAngles{ 0.0F, 1.570796F, -1.570796F },
                       SEulerAngles{ 0.0F, -1.570796F, -3.141593F },
                       SEulerAngles{ 0.0F, 1.570796F, -1.047198F },
                       SEulerAngles{ 0.0F, -1.570796F, -0.261799F } };

  for (size_t iTestIndex = 0; iTestIndex < koTestInputs.size(); ++iTestIndex)
  {
    const SEulerAngles& korTestInput = koTestInputs[iTestIndex];
    const SEulerAngles& korExpectedResult = koExpectedResults[iTestIndex];

    SEulerAngles oResult = NNavigationUtilities::EulerAnglesToEulerAngles312(korTestInput);

    EXPECT_NEAR(oResult.fRoll_, korExpectedResult.fRoll_, 2e-6F);
    EXPECT_NEAR(oResult.fPitch_, korExpectedResult.fPitch_, 2e-6F);
    EXPECT_NEAR(oResult.fYaw_, korExpectedResult.fYaw_, 2e-6F);
  }
}
