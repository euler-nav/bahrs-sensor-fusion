/// @file CParityMonitorUT.cpp
/// @brief Unit tests for the parity monitor.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "CParityMonitor.h"

class CParityMonitorAccessor
{
public:
  static float ComputeDecisionVariable(CParityMonitor& oMonitor,
                                       const Eigen::Vector3f& korSignals,
                                       const Eigen::Vector3f& korVariances,
                                       int iSignalCount)
  {
    return oMonitor.computeDecisionVariable(korSignals, korVariances, iSignalCount);
  }

  static CParityMonitor::SParameters GetParameters(CParityMonitor& oMonitor)
  {
    return oMonitor.oParams_;
  }

private:

protected:

};

TEST(CParityMonitor, CParityMonitor)
{
  CParityMonitor::SParameters oMonitorParams;

  //
  // Test 1
  //

  oMonitorParams.fDecisionThreshold2_ = 3.0F;
  oMonitorParams.fDecisionThreshold3_ = 2.0F;
  oMonitorParams.fDecisionThresholdLowpass2_ = 5.0F;
  oMonitorParams.fDecisionThresholdLowpass3_ = 8.3F;
  oMonitorParams.fLowpassFilterCutoffFreq_ = 11.0F;
  oMonitorParams.fSignalSamplingFreq_ = 200.0F;

  CParityMonitor* opMonitor = new CParityMonitor(oMonitorParams);

  CParityMonitor::SParameters oParams = CParityMonitorAccessor::GetParameters(*opMonitor);
  EXPECT_FLOAT_EQ(oParams.fDecisionThreshold2_, oMonitorParams.fDecisionThreshold2_);
  EXPECT_FLOAT_EQ(oParams.fDecisionThreshold3_, oMonitorParams.fDecisionThreshold3_);
  EXPECT_FLOAT_EQ(oParams.fDecisionThresholdLowpass2_, oMonitorParams.fDecisionThresholdLowpass2_);
  EXPECT_FLOAT_EQ(oParams.fDecisionThresholdLowpass3_, oMonitorParams.fDecisionThresholdLowpass3_);
  EXPECT_FLOAT_EQ(oParams.fLowpassFilterCutoffFreq_, oMonitorParams.fLowpassFilterCutoffFreq_);
  EXPECT_FLOAT_EQ(oParams.fSignalSamplingFreq_, oMonitorParams.fSignalSamplingFreq_);

  delete opMonitor;

  //
  // Test 2
  //

  oMonitorParams.fDecisionThreshold2_ = 1.0F;
  oMonitorParams.fDecisionThreshold3_ = 3.0F;
  oMonitorParams.fDecisionThresholdLowpass2_ = 55.0F;
  oMonitorParams.fDecisionThresholdLowpass3_ = 80.3F;
  oMonitorParams.fLowpassFilterCutoffFreq_ = 1.0F;
  oMonitorParams.fSignalSamplingFreq_ = 20.0F;

  opMonitor = new CParityMonitor(oMonitorParams);

  oParams = CParityMonitorAccessor::GetParameters(*opMonitor);
  EXPECT_FLOAT_EQ(oParams.fDecisionThreshold2_, oMonitorParams.fDecisionThreshold2_);
  EXPECT_FLOAT_EQ(oParams.fDecisionThreshold3_, oMonitorParams.fDecisionThreshold3_);
  EXPECT_FLOAT_EQ(oParams.fDecisionThresholdLowpass2_, oMonitorParams.fDecisionThresholdLowpass2_);
  EXPECT_FLOAT_EQ(oParams.fDecisionThresholdLowpass3_, oMonitorParams.fDecisionThresholdLowpass3_);
  EXPECT_FLOAT_EQ(oParams.fLowpassFilterCutoffFreq_, oMonitorParams.fLowpassFilterCutoffFreq_);
  EXPECT_FLOAT_EQ(oParams.fSignalSamplingFreq_, oMonitorParams.fSignalSamplingFreq_);
}

TEST(CParityMonitor, DetectFailures)
{
  CParityMonitor::SParameters oMonitorParams;
  NMonitorTypes::EDetectionResult eDetectionResult;

  oMonitorParams.fDecisionThreshold2_ = 5.99F;
  oMonitorParams.fDecisionThreshold3_ = 7.81F;
  oMonitorParams.fDecisionThresholdLowpass2_ = 5.89F;
  oMonitorParams.fDecisionThresholdLowpass3_ = 7.81F;
  oMonitorParams.fLowpassFilterCutoffFreq_ = 2.0F;
  oMonitorParams.fSignalSamplingFreq_ = 200.0F;

  CParityMonitor oMonitor1(oMonitorParams);

  Eigen::Vector2f oParityVectorOffset;
  oParityVectorOffset.setZero();

  //
  // Test 1. Invalid signal number.
  //

  Eigen::Vector3f oSignals({ 1.0F, 0.0F, 1.0F });
  Eigen::Vector3f oVariances({ 1.0F, 1.0F, 1.0F });
  int iSignalCount = -1;

  eDetectionResult = oMonitor1.DetectFailures(oSignals, oVariances, oSignals, oVariances, iSignalCount);
  EXPECT_EQ(eDetectionResult, NMonitorTypes::EDetectionResult::eInvalid);

  iSignalCount = 0;
  eDetectionResult = oMonitor1.DetectFailures(oSignals, oVariances, oSignals, oVariances, iSignalCount);
  EXPECT_EQ(eDetectionResult, NMonitorTypes::EDetectionResult::eInvalid);

  iSignalCount = 4;
  eDetectionResult = oMonitor1.DetectFailures(oSignals, oVariances, oSignals, oVariances, iSignalCount);
  EXPECT_EQ(eDetectionResult, NMonitorTypes::EDetectionResult::eInvalid);

  iSignalCount = 5;
  eDetectionResult = oMonitor1.DetectFailures(oSignals, oVariances, oSignals, oVariances, iSignalCount);
  EXPECT_EQ(eDetectionResult, NMonitorTypes::EDetectionResult::eInvalid);

  //
  // Test 2. Detection unavailable.
  //

  iSignalCount = 1;
  eDetectionResult = oMonitor1.DetectFailures(oSignals, oVariances, oSignals, oVariances, iSignalCount);
  EXPECT_EQ(eDetectionResult, NMonitorTypes::EDetectionResult::eUnavailable);

  //
  // Test 3. 2 inputs, no failure.
  //

  oSignals = Eigen::Vector3f({ 3.0F, 3.3F, 0.0F });
  oVariances = Eigen::Vector3f({ 0.1F, 0.2F, 1.0F });
  iSignalCount = 2;

  eDetectionResult = oMonitor1.DetectFailures(oSignals, oVariances, oSignals, oVariances, iSignalCount);
  EXPECT_EQ(eDetectionResult, NMonitorTypes::EDetectionResult::eGood);

  //
  // Test 3. 2 inputs, failure.
  //

  oSignals = Eigen::Vector3f({ 5.0F, 3.3F, 0.0F });
  oVariances = Eigen::Vector3f({ 0.1F, 0.2F, 1.0F });
  iSignalCount = 2;

  eDetectionResult = oMonitor1.DetectFailures(oSignals, oVariances, oSignals, oVariances, iSignalCount);
  EXPECT_EQ(eDetectionResult, NMonitorTypes::EDetectionResult::eFailure);

  //
  // Test 4. 3 inputs, no failure.
  //

  oSignals = Eigen::Vector3f({ 3.0F, 3.3F, 2.7F });
  oVariances = Eigen::Vector3f({ 0.1F, 0.2F, 0.1F });
  iSignalCount = 3;

  eDetectionResult = oMonitor1.DetectFailures(oSignals, oVariances, oSignals, oVariances, iSignalCount);
  EXPECT_EQ(eDetectionResult, NMonitorTypes::EDetectionResult::eGood);

  //
  // Test 5. 3 inputs, failure.
  //

  oSignals = Eigen::Vector3f({ 5.0F, 3.3F, 3.0F });
  oVariances = Eigen::Vector3f({ 0.1F, 0.2F, 0.1F });
  iSignalCount = 2;

  eDetectionResult = oMonitor1.DetectFailures(oSignals, oVariances, oSignals, oVariances, iSignalCount);
  EXPECT_EQ(eDetectionResult, NMonitorTypes::EDetectionResult::eFailure);
}

TEST(CParityMonitor, FindFaultySensor)
{
  CParityMonitor::SParameters oMonitorParams;
  NMonitorTypes::EIsolationResult eIsolationResult;

  oMonitorParams.fDecisionThreshold2_ = 5.99F;
  oMonitorParams.fDecisionThreshold3_ = 7.81F;
  oMonitorParams.fDecisionThresholdLowpass2_ = 5.89F;
  oMonitorParams.fDecisionThresholdLowpass3_ = 7.81F;
  oMonitorParams.fLowpassFilterCutoffFreq_ = 2.0F;
  oMonitorParams.fSignalSamplingFreq_ = 200.0F;

  CParityMonitor oMonitor1(oMonitorParams);

  CParityMonitor::SParityVectorOffsets oParityVectorOffsets;

  //
  // Test 1. Invalid signal number.
  //

  Eigen::Vector3f oSignals({ 1.0F, 0.0F, 1.0F });
  Eigen::Vector3f oVariances({ 1.0F, 1.0F, 1.0F });
  int iSignalCount = -1;
  int iFaultySensorIndex = -1;

  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eInvalid);

  iSignalCount = 0;
  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eInvalid);

  iSignalCount = 4;
  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eInvalid);

  iSignalCount = 5;
  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eInvalid);

  //
  // Test 2. Isolation unavailable.
  //

  iSignalCount = 1;
  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eUnavailable);

  iSignalCount = 2;
  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eUnavailable);

  //
  // Test 3. Isolation successful.
  //

  oSignals = Eigen::Vector3f({ 5.0F, 3.3F, 3.0F });
  oVariances = Eigen::Vector3f({ 0.01F, 0.02F, 0.01F });
  iSignalCount = 3;
  int iFaultySensorRef = 0;

  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eGood);
  EXPECT_EQ(iFaultySensorIndex, iFaultySensorRef);

  oSignals = Eigen::Vector3f({ 2.9F, 5.3F, 3.0F });
  oVariances = Eigen::Vector3f({ 0.01F, 0.02F, 0.01F });
  iSignalCount = 3;
  iFaultySensorRef = 1;

  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eGood);
  EXPECT_EQ(iFaultySensorIndex, iFaultySensorRef);

  oSignals = Eigen::Vector3f({ 2.9F, 3.3F, 4.0F });
  oVariances = Eigen::Vector3f({ 0.01F, 0.02F, 0.01F });
  iSignalCount = 3;
  iFaultySensorRef = 2;

  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eGood);
  EXPECT_EQ(iFaultySensorIndex, iFaultySensorRef);

  //
  // Test 3. Isolation failed.
  //

  oSignals = Eigen::Vector3f({ 4.0F, 5.3F, 3.0F });
  oVariances = Eigen::Vector3f({ 0.01F, 0.02F, 0.01F });
  iSignalCount = 3;

  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eFailed);

  oSignals = Eigen::Vector3f({ 2.9F, 5.3F, 1.0F });
  oVariances = Eigen::Vector3f({ 0.01F, 0.02F, 0.01F });
  iSignalCount = 3;

  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eFailed);

  oSignals = Eigen::Vector3f({ 1.9F, 3.3F, 7.0F });
  oVariances = Eigen::Vector3f({ 0.01F, 0.02F, 0.01F });
  iSignalCount = 3;

  eIsolationResult = oMonitor1.FindFaultySensor(oSignals, oVariances, oSignals, oVariances, iSignalCount, iFaultySensorIndex);
  EXPECT_EQ(eIsolationResult, NMonitorTypes::EIsolationResult::eFailed);
}

TEST(CParityMonitor, computeDecisionVariable)
{
  CParityMonitor::SParameters oMonitorParams;
  CParityMonitor oMonitor(oMonitorParams);

  Eigen::Vector2f oParityVectorOffset;
  oParityVectorOffset.setZero();

  //
  // Test 1
  //

  Eigen::Vector3f oSignals({ 1.0F, 0.0F, 1.0F });
  Eigen::Vector3f oVariances({ 1.0F, 1.0F, 1.0F });
  int iSignalCount = 3;

  float fDecisionVariable = CParityMonitorAccessor::ComputeDecisionVariable(oMonitor, oSignals, oVariances, iSignalCount);
  EXPECT_FLOAT_EQ(fDecisionVariable, 0.66666666F);

  //
  // Test 2
  //
  oSignals = Eigen::Vector3f({ -1.0F, 0.0F, 1.0F });
  oVariances = Eigen::Vector3f({ 1.0F, 2.0F, 3.0F });
  iSignalCount = 3;

  fDecisionVariable = CParityMonitorAccessor::ComputeDecisionVariable(oMonitor, oSignals, oVariances, iSignalCount);
  EXPECT_FLOAT_EQ(fDecisionVariable, 1.09090909F);

  //
  // Test 3
  //
  oSignals = Eigen::Vector3f({ -11.0F, -5.0F, 10.0F });
  oVariances = Eigen::Vector3f({ 10.0F, 2.0F, 3.5F });
  iSignalCount = 3;

  fDecisionVariable = CParityMonitorAccessor::ComputeDecisionVariable(oMonitor, oSignals, oVariances, iSignalCount);
  EXPECT_FLOAT_EQ(fDecisionVariable, 52.548387F);

  //
  // Test 4
  //
  oSignals = Eigen::Vector3f({ 1.0F, 0.0F, 10.0F });
  oVariances = Eigen::Vector3f({ 1.0F, 1.0F, 3.5F });
  iSignalCount = 2;

  fDecisionVariable = CParityMonitorAccessor::ComputeDecisionVariable(oMonitor, oSignals, oVariances, iSignalCount);
  EXPECT_FLOAT_EQ(fDecisionVariable, 0.5F);

  //
  // Test 5
  //
  oSignals = Eigen::Vector3f({ -7.0F, 6.0F, 0.0F });
  oVariances = Eigen::Vector3f({ 2.0F, 5.0F, 0.0F });
  iSignalCount = 2;

  fDecisionVariable = CParityMonitorAccessor::ComputeDecisionVariable(oMonitor, oSignals, oVariances, iSignalCount);
  EXPECT_FLOAT_EQ(fDecisionVariable, 24.142857F);

  //
  // Test 6
  //
  oSignals = Eigen::Vector3f({ -7.0F, -6.0F, 0.0F });
  oVariances = Eigen::Vector3f({ 20.0F, 8.0F, 0.0F });
  iSignalCount = 2;

  fDecisionVariable = CParityMonitorAccessor::ComputeDecisionVariable(oMonitor, oSignals, oVariances, iSignalCount);
  EXPECT_FLOAT_EQ(fDecisionVariable, 0.035714317F);

}


