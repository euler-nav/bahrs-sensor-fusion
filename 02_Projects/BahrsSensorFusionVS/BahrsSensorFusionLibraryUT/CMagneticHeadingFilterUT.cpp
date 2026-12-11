/// @file CMagneticHeadingFilterUT.cpp
/// @brief Unit tests for the magnetic heading filter.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "CMagneticHeadingFilter.h"
#include "CMathConstants.h"
#include <random>
#include <array>

using namespace NNavigationUtilities;

/// ## Test design
/// The API CMagneticHeadingFilter::SetInput is called several times with
/// different inputs. The test shall validate that the internal storage is
/// set properly.
TEST(CMagneticHeadingFilter, SetAttitudeData)
{
  struct STestInput
  {
    STestInput(uint64_t uAttitudeTimeUs, float fRoll, float fPitch) :
      uAttitudeTimeUs_(uAttitudeTimeUs),
      fRoll_(fRoll),
      fPitch_(fPitch)
    {};

    uint64_t uAttitudeTimeUs_;
    float fRoll_;
    float fPitch_;
  };

  CMagneticHeadingFilter oFilter(NFusionLibCommon::ESensorId::eBmm150X1);

  std::array<STestInput, 5> testInputs{ STestInput(2300U, 0.5F, 0.7F),
                                        STestInput(1856783U, -0.5F, -0.5F),
                                        STestInput(456U, 0.0F, 0.0F),
                                        STestInput(0U, 2.5F, -3.7F),
                                        STestInput(198763456U, -13.2F, -50.7F) };

  for (auto& testInput : testInputs)
  {
    oFilter.SetInput(testInput.uAttitudeTimeUs_, testInput.fRoll_, testInput.fPitch_);

    EXPECT_EQ(oFilter.oAttitudeTmp_.uAttitudeTimeUs_, testInput.uAttitudeTimeUs_);
    EXPECT_EQ(oFilter.oAttitudeTmp_.fRoll_, testInput.fRoll_);
    EXPECT_EQ(oFilter.oAttitudeTmp_.fPitch_, testInput.fPitch_);
  }
}

/// ## Test design
/// The test verifies that the API makes a proper snapshot of inputs.
/// Test sequence:
///    1. Call CMagneticHeadingFilter::SetInput API with test arguments
///    2. Temporary input data CMagneticHeadingFilter::oAttitudeTmp_ SHALL NOT be the same a input snaphot CMagneticHeadingFilter::oAttitude_
///    3. Call the API CMagneticHeadingFilter::PrepareInputs
///    4. Temporary input data CMagneticHeadingFilter::oAttitudeTmp_ SHALL be the same a input snaphot CMagneticHeadingFilter::oAttitude_
TEST(CMagneticHeadingFilter, PrepareInputs)
{
  constexpr int iTestInputCount = 5;

  std::array<uint64_t, iTestInputCount> aoTestTimestamps { 101000U, 1234567890U, 1U, 65345U, 987654321U };
  std::array<float, iTestInputCount> aoRoll{ 2.4F, 0.0F, 1.3F, -4.34F, -0.76F };
  std::array<float, iTestInputCount> aoPitch{ -1.2F, 0.7F, -2.38F, 1.35F, -1.76F };

  CMagneticHeadingFilter oFilter(NFusionLibCommon::ESensorId::eBmm150X1);

  for (int iIndex = 0; iIndex < iTestInputCount; ++iIndex)
  {
    oFilter.SetInput(aoTestTimestamps[iIndex], aoRoll[iIndex], aoPitch[iIndex]);

    EXPECT_NE(oFilter.oAttitudeTmp_.uAttitudeTimeUs_, oFilter.oAttitude_.uAttitudeTimeUs_);
    EXPECT_NE(oFilter.oAttitudeTmp_.fRoll_, oFilter.oAttitude_.fRoll_);
    EXPECT_NE(oFilter.oAttitudeTmp_.fPitch_, oFilter.oAttitude_.fPitch_);

    oFilter.PrepareInputs();

    EXPECT_EQ(oFilter.oAttitudeTmp_.uAttitudeTimeUs_, oFilter.oAttitude_.uAttitudeTimeUs_);
    EXPECT_EQ(oFilter.oAttitudeTmp_.fRoll_, oFilter.oAttitude_.fRoll_);
    EXPECT_EQ(oFilter.oAttitudeTmp_.fPitch_, oFilter.oAttitude_.fPitch_);
  }
}

class CMagneticHeadingFilterStepTest : public ::testing::Test
{
protected:
  void SetUp() override
  {

  }

  float computeReferenceHeading(float fRoll,
                                float fPitch,
                                const NFusionLibCommon::SMagnetometerData& korMagData)
  {
    float B_h1 = std::cos(fPitch) * korMagData.oInductionVectorInGauss_(0) + \
                 std::sin(fRoll) * std::sin(fPitch) * korMagData.oInductionVectorInGauss_(1) + \
                 std::cos(fRoll) * std::sin(fPitch) * korMagData.oInductionVectorInGauss_(2);

    float B_h2 = std::cos(fRoll) * korMagData.oInductionVectorInGauss_(1) - std::sin(fRoll) * korMagData.oInductionVectorInGauss_(2);

    float fHeading = std::atan2(-B_h2, B_h1);

    if (fHeading < 0.0F)
    {
      fHeading += CMathConstants::skfTwoPi_;
    }

    return fHeading;
  }

  std::mt19937 oRng_{ 1573 };
  std::normal_distribution<float> oNormDist_{ 0.0F, 1.0F };
};

/// ## Test design
/// Attitude data and magnetometer data are received at approximately 10Hz with a small jitter.
/// Attitude data is constant. Magnetometer measurements are constant.
/// Calls to CMagneticHeadingFilter::Step() are delayed no more than 200ms.
///
/// ## Expected result
/// Valid magnetic heading is computed for different combinations of attitude inputs and magnetic measurements.
/// After every call to CMagneticHeadingFilter::Step(), calls to CMagneticHeadingFilter::GetOutput()
/// return valid output data. Provided magnetic heading shall match exactly the value computed
/// according to the formula provided in the requirements document.
TEST_F(CMagneticHeadingFilterStepTest, StepNormalCase)
{
  // Prepare time series
  const uint64_t uDeltaTimeUs = 100000U;
  const uint64_t uStartTimeUs = 2300000U;
  constexpr int iEpochCount = 10;

  std::array<uint64_t, iEpochCount> oAttitudeJitterUs{ 100U, 200U, 13U, 45U, 500U, 444U, 787U, 50000U, 10450U, 0U };
  std::array<uint64_t, iEpochCount> oApiCallJitterUs{ 10U, 26U, 1300U, 458U, 50U, 324U, 77U, 5000U, 0U, 0U };
  std::array<uint64_t, iEpochCount> oMagnetometerDataJitterUs{ 105U, 50U, 1300U, 75U, 980U, 4U, 0U, 5000U, 100000U, 87U };

  // Prepare roll and pitch inputs
  std::array<float, 7> oRollInput{ -CMathConstants::skfPi_,
                                   -2.0F / 3.0F * CMathConstants::skfPi_,
                                   -1.0F / 3.0F * CMathConstants::skfPi_,
                                   0.0F,
                                   1.0F / 3.0F * CMathConstants::skfPi_,
                                   2.0F / 3.0F * CMathConstants::skfPi_,
                                   CMathConstants::skfPi_ };

  std::array<float, 5> oPitchInput{ -1.0F / 3.0F * CMathConstants::skfPi_,
                                    -1.0F / 6.0F * CMathConstants::skfPi_,
                                    0.0F,
                                    1.0F / 6.0F * CMathConstants::skfPi_,
                                    1.0F / 3.0F * CMathConstants::skfPi_ };

  // Simulate random magnetometer data
  std::vector<std::array<float, 3>> oMagDataInput;

  while (oMagDataInput.size() < 10)
  {
    oMagDataInput.push_back({ oNormDist_(oRng_), oNormDist_(oRng_), oNormDist_(oRng_) });
  }

  // Run the test for all combination of inputs
  for (float fRoll : oRollInput)
  {
    for (float fPitch : oPitchInput)
    {
      for (auto& oMagData : oMagDataInput)
      {
        uint64_t uCurrentTimeUs = uStartTimeUs;
        CMagneticHeadingFilter oFilter(NFusionLibCommon::ESensorId::eBmm150X1);

        for (int iEpoch = 0; iEpoch < iEpochCount; ++iEpoch)
        {
          oFilter.SetInput(uCurrentTimeUs - oAttitudeJitterUs[iEpoch], fRoll, fPitch);
          oFilter.PrepareInputs();

          NFusionLibCommon::SMagnetometerData oMagMeas;
          oMagMeas.uTimestampUs_ = uCurrentTimeUs - oMagnetometerDataJitterUs[iEpoch];
          oMagMeas.eSensorId_ = NFusionLibCommon::ESensorId::eBmm150X1;
          oMagMeas.bValid_ = true;
          oMagMeas.oInductionVectorInGauss_(0) = oMagData[0];
          oMagMeas.oInductionVectorInGauss_(1) = oMagData[1];
          oMagMeas.oInductionVectorInGauss_(2) = oMagData[2];

          oFilter.Step(uCurrentTimeUs + oApiCallJitterUs[iEpoch], oMagMeas);
          auto oOutput = oFilter.GetOutput();

          EXPECT_TRUE(oOutput.bValid_);
          EXPECT_EQ(uCurrentTimeUs + oApiCallJitterUs[iEpoch], oOutput.uTimestampUs_);

          float fRefHeading = computeReferenceHeading(fRoll, fPitch, oMagMeas);
          EXPECT_NEAR(oOutput.fMagneticHeading_, fRefHeading, 1e-5F);

          uCurrentTimeUs += uDeltaTimeUs;
        }
      }
    }
  }
}

/// ## Test design
/// CMagneticHeading::Step() is called with up-to-date magnetometer measurement. Magnetometer time stamp
/// is close to current time. Age of the latest attitude data provided to the filter
/// exceeds CMagneticHeading::uMaxInputAgeUs_. Filter output is extracted after the call to the CMagneticHeading::Step().
/// More than one combination of attitude inputs and magnetometer measurements shall be tested.
///
/// ## Test Preconditions
/// Filter object is in initialized state and has valid attitude data.
///
/// ## Expected result
/// Filter results provided by CMagneticHeading::GetOutput() is marked invalid.
TEST_F(CMagneticHeadingFilterStepTest, StepAttitudeInputTooOld)
{
  constexpr int kiAttitudeInputCount = 4;
  std::array<uint64_t, kiAttitudeInputCount> oAttitudeTimesUs{ 400U, 1250U, 10000U, 2500000U };
  std::array<float, kiAttitudeInputCount> oRollInputs{ 0.65F, -1.56F, 0.0F, -2.567F};
  std::array<float, kiAttitudeInputCount> oPitchInputs{ -0.1F, 0.0F, 1.44F, 0.86F};

  std::vector<std::array<float, 3>> oMagneticInputs;

  for (int iIndex = 0; iIndex < oMagneticInputs.capacity(); ++iIndex)
  {
    oMagneticInputs.push_back({oNormDist_(oRng_), oNormDist_(oRng_) , oNormDist_(oRng_) });
  }

  // Below we test different combinations of inputs
  for (int iAttitudeIndex = 0; iAttitudeIndex < kiAttitudeInputCount; ++iAttitudeIndex)
  {
    CMagneticHeadingFilter oFilter(NFusionLibCommon::ESensorId::eBmm150X1);

    oFilter.SetInput(oAttitudeTimesUs[iAttitudeIndex], oRollInputs[iAttitudeIndex], oPitchInputs[iAttitudeIndex]);

    for (const auto& oMagData : oMagneticInputs)
    {
      // Make filter initialized
      NFusionLibCommon::SMagnetometerData oMagMeas;

      oMagMeas.uTimestampUs_ = oAttitudeTimesUs[iAttitudeIndex];
      oMagMeas.eSensorId_ = NFusionLibCommon::ESensorId::eBmm150X1;
      oMagMeas.bValid_ = true;
      oMagMeas.oInductionVectorInGauss_(0) = oMagData[0];
      oMagMeas.oInductionVectorInGauss_(1) = oMagData[1];
      oMagMeas.oInductionVectorInGauss_(2) = oMagData[2];

      oFilter.Step(oAttitudeTimesUs[iAttitudeIndex], oMagMeas);

      auto oOutput = oFilter.GetOutput();

      ASSERT_TRUE(oOutput.bValid_);

      int kiTrialDelayCount = 5;
      const uint64_t kuDelayStep = 200000U;
      uint64_t uCurrentTime = oAttitudeTimesUs[iAttitudeIndex] + CMagneticHeadingFilter::skuMaxInputAgeUs_ + 1U;

      while ((kiTrialDelayCount--) > 0)
      {
        oMagMeas.uTimestampUs_ = uCurrentTime;

        oFilter.Step(uCurrentTime, oMagMeas);
        oOutput = oFilter.GetOutput();

        EXPECT_FALSE(oOutput.bValid_);

        uCurrentTime += kuDelayStep;
      }
    }
  }
}

/// ## Test design
/// CMagneticHeading::Step() is called with out-of-date magnetometer measurement. Age of the latest attitude
/// data provided to the filter exceeds CMagneticHeading::uMaxInputAgeUs_. Attitude input time stamp
/// is close to current time. Filter output is extracted after the call to the CMagneticHeading::Step().
/// More than one combination of attitude inputs and magnetometer measurements shall be tested.
///
/// ## Test Preconditions
/// Filter object is in initialized state and has valid attitude data.
///
/// ## Expected result
/// Filter results provided by CMagneticHeading::GetOutput() is marked invalid.
TEST_F(CMagneticHeadingFilterStepTest, StepMagnetometerDataTooOld)
{
  constexpr int kiAttitudeInputCount = 4;
  std::array<uint64_t, kiAttitudeInputCount> oAttitudeTimesUs{ 1000000U, 3567006U, 10500100U, 96000529U };
  std::array<float, kiAttitudeInputCount> oRollInputs{ -0.5F, 0.56F, 0.0F, -0.567F };
  std::array<float, kiAttitudeInputCount> oPitchInputs{ 0.18F, 1.0F, 0.44F, -0.86F };

  std::vector<std::array<float, 3>> oMagneticInputs;

  for (int iIndex = 0; iIndex < oMagneticInputs.capacity(); ++iIndex)
  {
    oMagneticInputs.push_back({ oNormDist_(oRng_), oNormDist_(oRng_) , oNormDist_(oRng_) });
  }

  // Below we test different combinations of inputs
  for (int iAttitudeIndex = 0; iAttitudeIndex < kiAttitudeInputCount; ++iAttitudeIndex)
  {
    CMagneticHeadingFilter oFilter(NFusionLibCommon::ESensorId::eBmm150X1);

    oFilter.SetInput(oAttitudeTimesUs[iAttitudeIndex], oRollInputs[iAttitudeIndex], oPitchInputs[iAttitudeIndex]);

    for (const auto& oMagData : oMagneticInputs)
    {
      // Make filter initialized
      NFusionLibCommon::SMagnetometerData oMagMeas;

      oMagMeas.uTimestampUs_ = oAttitudeTimesUs[iAttitudeIndex];
      oMagMeas.eSensorId_ = NFusionLibCommon::ESensorId::eBmm150X1;
      oMagMeas.bValid_ = true;
      oMagMeas.oInductionVectorInGauss_(0) = oMagData[0];
      oMagMeas.oInductionVectorInGauss_(1) = oMagData[1];
      oMagMeas.oInductionVectorInGauss_(2) = oMagData[2];

      oFilter.Step(oAttitudeTimesUs[iAttitudeIndex], oMagMeas);

      auto oOutput = oFilter.GetOutput();

      ASSERT_TRUE(oOutput.bValid_);

      int kiTrialDelayCount = 5;
      const uint64_t kuDelayStep = 502001U;
      uint64_t uCurrentTime = oAttitudeTimesUs[iAttitudeIndex] + CMagneticHeadingFilter::skuMaxInputAgeUs_ + 1U;

      while ((kiTrialDelayCount--) > 0)
      {
        oFilter.SetInput(uCurrentTime, oRollInputs[iAttitudeIndex], oPitchInputs[iAttitudeIndex]);
        oFilter.Step(uCurrentTime, oMagMeas); // Timestamp of the magnetometer measurement does not change
        oOutput = oFilter.GetOutput();

        EXPECT_FALSE(oOutput.bValid_);

        uCurrentTime += kuDelayStep;
      }
    }
  }
}

/// ## Test design
/// Establish a valid filter output and then call CMagneticHeadingFilter::Step() with
/// invalid magnetometer data (bValid_ == false).
///
/// ## Expected result
/// The call is ignored and the filter output remains unchanged.
TEST_F(CMagneticHeadingFilterStepTest, StepSkipsInvalidMagnetometerData)
{
  CMagneticHeadingFilter oFilter(NFusionLibCommon::ESensorId::eBmm150X1);

  NFusionLibCommon::SMagnetometerData oMagData;
  oMagData.eSensorId_ = NFusionLibCommon::ESensorId::eBmm150X1;
  oMagData.bValid_ = true;
  oMagData.uTimestampUs_ = 1000U;
  oMagData.oInductionVectorInGauss_(0) = 0.15F;
  oMagData.oInductionVectorInGauss_(1) = 0.35F;
  oMagData.oInductionVectorInGauss_(2) = -0.2F;

  oFilter.SetInput(1000U, 0.1F, -0.05F);
  oFilter.PrepareInputs();
  oFilter.Step(1000U, oMagData);

  const auto oOutputBefore = oFilter.GetOutput();
  ASSERT_TRUE(oOutputBefore.bValid_);

  oMagData.bValid_ = false;
  oMagData.uTimestampUs_ = 1200U;
  oFilter.Step(1200U, oMagData);

  const auto oOutputAfter = oFilter.GetOutput();

  EXPECT_EQ(oOutputAfter.bValid_, oOutputBefore.bValid_);
  EXPECT_EQ(oOutputAfter.uTimestampUs_, oOutputBefore.uTimestampUs_);
  EXPECT_EQ(oOutputAfter.fMagneticHeading_, oOutputBefore.fMagneticHeading_);
}

/// ## Test design
/// Establish a valid filter output and then call CMagneticHeadingFilter::Step() with
/// a magnetometer measurement from a different sensor id.
///
/// ## Expected result
/// The call is ignored and the filter output remains unchanged.
TEST_F(CMagneticHeadingFilterStepTest, StepSkipsMismatchedMagnetometerSensorId)
{
  CMagneticHeadingFilter oFilter(NFusionLibCommon::ESensorId::eBmm150X1);

  NFusionLibCommon::SMagnetometerData oMagData;
  oMagData.eSensorId_ = NFusionLibCommon::ESensorId::eBmm150X1;
  oMagData.bValid_ = true;
  oMagData.uTimestampUs_ = 2000U;
  oMagData.oInductionVectorInGauss_(0) = 0.22F;
  oMagData.oInductionVectorInGauss_(1) = -0.31F;
  oMagData.oInductionVectorInGauss_(2) = 0.17F;

  oFilter.SetInput(2000U, -0.12F, 0.07F);
  oFilter.PrepareInputs();
  oFilter.Step(2000U, oMagData);

  const auto oOutputBefore = oFilter.GetOutput();
  ASSERT_TRUE(oOutputBefore.bValid_);

  oMagData.eSensorId_ = NFusionLibCommon::ESensorId::eBmm150X2;
  oMagData.uTimestampUs_ = 2200U;
  oFilter.Step(2200U, oMagData);

  const auto oOutputAfter = oFilter.GetOutput();

  EXPECT_EQ(oOutputAfter.bValid_, oOutputBefore.bValid_);
  EXPECT_EQ(oOutputAfter.uTimestampUs_, oOutputBefore.uTimestampUs_);
  EXPECT_EQ(oOutputAfter.fMagneticHeading_, oOutputBefore.fMagneticHeading_);
}

/// ## Test design
/// We set the private field CMagneticHeadingFilter::oOutput_ to different values and verify
/// that the getter returns correct results.
TEST(CMagneticHeadingFilter, GetOutput)
{
  constexpr int iTestInputCount = 5;

  std::array<uint64_t, iTestInputCount> aoTestTimestamps{ 4500U, 100000U, 101U, 10100001U, 324000567U };
  std::array<float, iTestInputCount> aoMagneticHeading{ 2.3F, -1.0F, 1.3F, 0.34F, -0.82F };
  std::array<bool, iTestInputCount> aoValid{ false, true, true, false, false };

  CMagneticHeadingFilter oFilter(NFusionLibCommon::ESensorId::eBmm150X1);

  for (int iIndex = 0; iIndex < iTestInputCount; ++iIndex)
  {
    oFilter.oOutput_.bValid_ = aoValid[iIndex];
    oFilter.oOutput_.uTimestampUs_ = aoTestTimestamps[iIndex];
    oFilter.oOutput_.fMagneticHeading_ = aoMagneticHeading[iIndex];

    auto oOutput = oFilter.GetOutput();

    EXPECT_EQ(oOutput.bValid_, aoValid[iIndex]);
    EXPECT_EQ(oOutput.uTimestampUs_, aoTestTimestamps[iIndex]);
    EXPECT_EQ(oOutput.fMagneticHeading_, aoMagneticHeading[iIndex]);
  }
}

/// ## Test design
/// Verify that the filter objects reverts to initial state after calls to CMagneticHeadingFilter::Reset.
TEST(CMagneticHeadingFilter, Reset)
{
  CMagneticHeadingFilter oObjectAtInitialState(NFusionLibCommon::ESensorId::eBmm150X1);
  CMagneticHeadingFilter oFilter(NFusionLibCommon::ESensorId::eBmm150X1);

  for (int iRepeat = 0; iRepeat < 3; ++iRepeat)
  {
    oFilter.oAttitudeTmp_.uAttitudeTimeUs_ = 123U + static_cast<uint64_t>(iRepeat);
    oFilter.oAttitudeTmp_.fRoll_ = 0.1F * static_cast<float>(iRepeat + 1);
    oFilter.oAttitudeTmp_.fPitch_ = -0.2F * static_cast<float>(iRepeat + 1);
    oFilter.oAttitudeTmp_.bValid_ = true;

    oFilter.oAttitude_.uAttitudeTimeUs_ = 456U + static_cast<uint64_t>(iRepeat);
    oFilter.oAttitude_.fRoll_ = -0.3F * static_cast<float>(iRepeat + 1);
    oFilter.oAttitude_.fPitch_ = 0.4F * static_cast<float>(iRepeat + 1);
    oFilter.oAttitude_.bValid_ = true;

    oFilter.fFilteredHeading_ = 1.0F + static_cast<float>(iRepeat);
    oFilter.bIsFilterInitialized_ = true;

    oFilter.oOutput_.bValid_ = true;
    oFilter.oOutput_.fMagneticHeading_ = 2.0F + static_cast<float>(iRepeat);
    oFilter.oOutput_.uTimestampUs_ = 789U + static_cast<uint64_t>(iRepeat);

    oFilter.Reset();

    EXPECT_EQ(oFilter.keMagnetometerId_, oObjectAtInitialState.keMagnetometerId_);

    EXPECT_EQ(oFilter.oAttitudeTmp_.uAttitudeTimeUs_, oObjectAtInitialState.oAttitudeTmp_.uAttitudeTimeUs_);
    EXPECT_EQ(oFilter.oAttitudeTmp_.fRoll_, oObjectAtInitialState.oAttitudeTmp_.fRoll_);
    EXPECT_EQ(oFilter.oAttitudeTmp_.fPitch_, oObjectAtInitialState.oAttitudeTmp_.fPitch_);
    EXPECT_EQ(oFilter.oAttitudeTmp_.bValid_, oObjectAtInitialState.oAttitudeTmp_.bValid_);

    EXPECT_EQ(oFilter.oAttitude_.uAttitudeTimeUs_, oObjectAtInitialState.oAttitude_.uAttitudeTimeUs_);
    EXPECT_EQ(oFilter.oAttitude_.fRoll_, oObjectAtInitialState.oAttitude_.fRoll_);
    EXPECT_EQ(oFilter.oAttitude_.fPitch_, oObjectAtInitialState.oAttitude_.fPitch_);
    EXPECT_EQ(oFilter.oAttitude_.bValid_, oObjectAtInitialState.oAttitude_.bValid_);

    EXPECT_EQ(oFilter.fFilteredHeading_, oObjectAtInitialState.fFilteredHeading_);
    EXPECT_EQ(oFilter.bIsFilterInitialized_, oObjectAtInitialState.bIsFilterInitialized_);

    EXPECT_EQ(oFilter.oOutput_.bValid_, oObjectAtInitialState.oOutput_.bValid_);
    EXPECT_EQ(oFilter.oOutput_.fMagneticHeading_, oObjectAtInitialState.oOutput_.fMagneticHeading_);
    EXPECT_EQ(oFilter.oOutput_.uTimestampUs_, oObjectAtInitialState.oOutput_.uTimestampUs_);
  }
}
