/// @file CImuMonitorUT.cpp
/// @brief Unit tests for the IMU monitor.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "CImuMonitor.h"

// Traits for hardware versions
struct SImuMonitorTraitsBahrsV2
{
  using MonitorType = CImuMonitorBahrsV2;
  using RedundantInputType = NImuMonitorApi::CRedundantInputDataBahrsV2;
  using PolicyType = CImuMonitorPolicyBahrsV2;
  static constexpr const char* kcpDebugCsv = "imu_monitor_debug_output_bahrs_v2.csv";
};

struct SImuMonitorTraitsBahrsV3
{
  using MonitorType = CImuMonitorBahrsV3;
  using RedundantInputType = NImuMonitorApi::CRedundantInputDataBahrsV3;
  using PolicyType = CImuMonitorPolicyBahrsV3;
  static constexpr const char* kcpDebugCsv = "imu_monitor_debug_output_bahrs_v3.csv";
};

// Typed test fixture (renamed to avoid collisions with existing symbols)
template <class Traits>
class CImuMonitorTypedTest : public ::testing::Test
{
protected:
  using CImuMonitor = typename Traits::MonitorType;
  using CRedundantInputData = typename Traits::RedundantInputType;
  using CImuMonitorPolicy = typename Traits::PolicyType;

  static constexpr const char* skacpDebugOutputFilename = Traits::kcpDebugCsv;

  void SetUp() override
  {
    opMonitor_ = new CImuMonitor{ skacpDebugOutputFilename };
  }

  void TearDown() override
  {
    if (nullptr != opMonitor_)
    {
      delete opMonitor_;
      opMonitor_ = nullptr;
    }
  }

  using EScalarSignals = NImuMonitorApi::COutputData::EScalarSignals;
  using EDetectionResult = NImuMonitorApi::COutputData::EDetectionResult;
  using EIsolationResult = NImuMonitorApi::COutputData::EIsolationResult;
  using ERedundantSensorLabels = NMonitorTypes::SRedundantSensorDataArrayTemplate::EnumType;

  void SetImuSignalByLabel(float fValue, EScalarSignals eSignal, NFusionLibCommon::SImuMeasurement& orMeasurement)
  {
    switch (eSignal)
    {
    case EScalarSignals::eSpecificForceX:
      orMeasurement.fSpecificForceX_ = fValue;
      break;
    case EScalarSignals::eSpecificForceY:
      orMeasurement.fSpecificForceY_ = fValue;
      break;
    case EScalarSignals::eSpecificForceZ:
      orMeasurement.fSpecificForceZ_ = fValue;
      break;
    case EScalarSignals::eAngularRateX:
      orMeasurement.fAngularRateX_ = fValue;
      break;
    case EScalarSignals::eAngularRateY:
      orMeasurement.fAngularRateY_ = fValue;
      break;
    case EScalarSignals::eAngularRateZ:
      orMeasurement.fAngularRateZ_ = fValue;
      break;
    default:
      assert(false);
      break;
    }
  }

  static constexpr std::array<EScalarSignals, 6> skoSignalLabels_{ EScalarSignals::eSpecificForceX, EScalarSignals::eSpecificForceY, EScalarSignals::eSpecificForceZ,
                                                                   EScalarSignals::eAngularRateX, EScalarSignals::eAngularRateY, EScalarSignals::eAngularRateZ };

  void InitializeMonitorWithZeroOffsets()
  {
    NFusionLibCommon::SImuMeasurement oImuMeasurement1, oImuMeasurement2, oImuMeasurement3;

    oImuMeasurement1.bValid_ = true;
    oImuMeasurement1.eSensorId_ = CImuMonitorPolicy::skeSensorId1_;
    oImuMeasurement1.uTimestampUs_ = 0U;
    oImuMeasurement1.fSpecificForceX_ = 2.77F;
    oImuMeasurement1.fSpecificForceY_ = -8.00F;
    oImuMeasurement1.fSpecificForceZ_ = 1.65F;
    oImuMeasurement1.fAngularRateX_ = -0.97F;
    oImuMeasurement1.fAngularRateY_ = 1.13F;
    oImuMeasurement1.fAngularRateZ_ = -2.22F;

    oImuMeasurement2 = oImuMeasurement1;
    oImuMeasurement3 = oImuMeasurement1;

    oImuMeasurement2.eSensorId_ = CImuMonitorPolicy::skeSensorId2_;
    oImuMeasurement3.eSensorId_ = CImuMonitorPolicy::skeSensorId3_;

    for (int iEpoch = 0; iEpoch < 205; ++iEpoch)
    {
      CRedundantInputData oInput;

      oImuMeasurement1.uTimestampUs_ += 5000U;
      oImuMeasurement2.uTimestampUs_ += 5000U;
      oImuMeasurement3.uTimestampUs_ += 5000U;

      oInput.Set(oImuMeasurement1);
      oInput.Set(oImuMeasurement2);
      oInput.Set(oImuMeasurement3);

      if (nullptr != opMonitor_)
      {
        opMonitor_->RedundancyMonitor(oInput);
      }
    }
  }

  CImuMonitor* opMonitor_{ nullptr };
};

using ImuMonitorTestTypes = ::testing::Types<SImuMonitorTraitsBahrsV2, SImuMonitorTraitsBahrsV3>;
TYPED_TEST_SUITE(CImuMonitorTypedTest, ImuMonitorTestTypes);

/// @brief Verify that the monitor state getter works as expected. 
TYPED_TEST(CImuMonitorTypedTest, GetState)
{
  using TestableMonitor = typename TestFixture::CImuMonitor;
  TestableMonitor oImuMonitor{ TestFixture::skacpDebugOutputFilename };

  using EMonitorState = NMonitorTypes::EMonitorState;

  EXPECT_EQ(oImuMonitor.GetState(), EMonitorState::eRunning);
}

/// ## Test design
///
/// The monitor is properly initialized. Then it is called with not valid input from inertial sensors.
///
/// ### Expected result
///
/// All output signals are marked "invalid".
TYPED_TEST(CImuMonitorTypedTest, RedundancyMonitorNoValidInput)
{
  this->InitializeMonitorWithZeroOffsets();

  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CImuMonitorPolicy = typename TestFixture::CImuMonitorPolicy;

  CRedundantInputData oInput;
  NImuMonitorApi::COutputData oOutput = this->opMonitor_->RedundancyMonitor(oInput);

  for (auto eLabel : TestFixture::skoSignalLabels_)
  {
    EXPECT_FALSE(oOutput.GetSignal(eLabel).bValid_);
  }

  std::array<NFusionLibCommon::SImuMeasurement, 3> oImuMeasurements{
    NFusionLibCommon::SImuMeasurement{ 8.8F, 3.10F, 0.6F, -0.7F, -0.13F, 3.22F, 1000U, CImuMonitorPolicy::skeSensorId1_, false },
    NFusionLibCommon::SImuMeasurement{ 0.44F, -67.2F, 12.8F, 10.0F, 1.1F, -4.77F, 1100U, CImuMonitorPolicy::skeSensorId2_, false },
    NFusionLibCommon::SImuMeasurement{ -1.9F, -2.10F, -6.1F, 1.7F, 11.0F, 3.4F, 3400119U, CImuMonitorPolicy::skeSensorId3_, false } };

  oInput.Set(oImuMeasurements[0]);
  oInput.Set(oImuMeasurements[1]);
  oInput.Set(oImuMeasurements[2]);

  oOutput = this->opMonitor_->RedundancyMonitor(oInput);

  for (auto eLabel : TestFixture::skoSignalLabels_)
  {
    EXPECT_FALSE(oOutput.GetSignal(eLabel).bValid_);
  }
}

/// ## Test design
/// 
/// The monitor is properly initialized. Then it received only one valid input and the redundancy-based check is triggered.
///
/// ### Expected result
///
/// -# The monitor provides the received IMU data to the output interface.
/// -# Detection status is "unavailable" for all IMU signals.
/// -# Isolation status is "invalid" for all IMU signals.
/// -# Isolated sensor ID is "unknown" for all IMU signals.
TYPED_TEST(CImuMonitorTypedTest, RedundancyMonitorOneValidInput)
{
  this->InitializeMonitorWithZeroOffsets();

  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CImuMonitorPolicy = typename TestFixture::CImuMonitorPolicy;

  std::array<NFusionLibCommon::SImuMeasurement, 3> oImuMeasurements{
    NFusionLibCommon::SImuMeasurement{ 8.8F, 3.10F, 0.6F, -0.7F, -0.13F, 3.22F, 1000U, CImuMonitorPolicy::skeSensorId1_, true },
    NFusionLibCommon::SImuMeasurement{ 0.44F, -67.2F, 12.8F, 10.0F, 1.1F, -4.77F, 1100U, CImuMonitorPolicy::skeSensorId2_, true },
    NFusionLibCommon::SImuMeasurement{ -1.9F, -2.10F, -6.1F, 1.7F, 11.0F, 3.4F, 3400119U, CImuMonitorPolicy::skeSensorId3_, true } };


  for (auto& oImuData : oImuMeasurements)
  {
    CRedundantInputData oInput;

    oInput.Set(oImuData);

    NImuMonitorApi::COutputData oOutput = this->opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : TestFixture::skoSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, TestFixture::EDetectionResult::eUnavailable);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, oImuData.eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, oImuData.uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(oImuData, eLabel));
    }
  }
}

/// ## Test design
///
/// The monitor is properly initialized. Before the redundancy-based check is triggered, the monitor
/// receives a pair of matching IMU measurements originating from two different sensors. The test shall include all
/// possible combinations of 2 IMU sensors.
///
/// ### Expected result
///
/// -# The monitor provides data of the IMU that has got higher priority, all the signals are valid.
/// -# Fault detection status is "good".
/// -# Fault isolation status is "invalid".
/// -# Isolated sensor ID is "unknown".
TYPED_TEST(CImuMonitorTypedTest, RedundancyMonitorTwoValidInputsNoFailure)
{
  this->InitializeMonitorWithZeroOffsets();

  using CImuDataPair = std::pair<NFusionLibCommon::SImuMeasurement, NFusionLibCommon::SImuMeasurement>;
  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CImuMonitorPolicy = typename TestFixture::CImuMonitorPolicy;

  const std::array<CImuDataPair, 3> koImuDataPairs{
    CImuDataPair{
      NFusionLibCommon::SImuMeasurement{ 8.0F, -2.10F, 0.6F, -0.704F, -0.033F, 3.225F, 1000U, CImuMonitorPolicy::skeSensorId1_, true },
      NFusionLibCommon::SImuMeasurement{ 8.05F, -2.16F, 0.61F, -0.706F, -0.032F, 3.220F, 1000U, CImuMonitorPolicy::skeSensorId2_, true }
    },
    CImuDataPair{
      NFusionLibCommon::SImuMeasurement{ 8.15F, -2.18F, 0.71F, -0.63F, -0.052F, 3.127F, 6005U, CImuMonitorPolicy::skeSensorId1_, true },
      NFusionLibCommon::SImuMeasurement{ 8.2F, -2.26F, 0.67F, -0.68F, -0.05F, 3.120F, 6010U, CImuMonitorPolicy::skeSensorId3_, true }
    },
    CImuDataPair{
      NFusionLibCommon::SImuMeasurement{ 8.235F, -2.38F, 0.73F, -0.76F, -0.132F, 3.157F, 11075U, CImuMonitorPolicy::skeSensorId2_, true },
      NFusionLibCommon::SImuMeasurement{ 8.21F, -2.3F, 0.79F, -0.78F, -0.10F, 3.162F, 11015U, CImuMonitorPolicy::skeSensorId3_, true }
    }
  };

  for (const auto& oPair : koImuDataPairs)
  {
    CRedundantInputData oInput;
    oInput.Set(oPair.first);
    oInput.Set(oPair.second);

    NImuMonitorApi::COutputData oOutput = this->opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : TestFixture::skoSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, TestFixture::EDetectionResult::eGood);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, oPair.first.eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, oPair.first.uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(oPair.first, eLabel));
    }
  }
}

/// ## Test design
/// 
/// The monitor is properly initialized. Before the redundancy-based check is triggered, the monitor
/// receives a pair of non-matching IMU measurements that are marked valid and originate from two different sensors.
/// After initialization the monitor shall receive inputs with 2 valid IMU measurements for 2 seconds, so that
/// the low-pass filtered decision variable stabilizes. Failures are simulated on all IMU signals sequentially.
/// More than 1 IMU measurement value set is checked. Different IMU sensor pairs need to be used as input.
/// 
/// ### Expected results
/// 
/// -# Error-free IMU signals are provided, marked valid, with detection status "good", isolation status "invalid".
/// -# Error-free IMU signals originate from the IMU sensor with the higher priority.
/// -# Simulated IMU signal failures are detected correctly.
/// -# Detection status of the faulty signal is "failure".
/// -# Isolation status of the faulty sensor is "unavailable".
/// -# Isolated sensor ID is "unknown" for all signals.
/// -# The provided IMU data (for the faulty signal) is the mean value of the two inputs.
/// -# Sensor ID of the faulty IMU signal is "unknown".
TYPED_TEST(CImuMonitorTypedTest, RedundancyMonitorTwoValidInputsWithFailure)
{
  using CImuDataPair = std::pair<NFusionLibCommon::SImuMeasurement, NFusionLibCommon::SImuMeasurement>;
  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CImuMonitorPolicy = typename TestFixture::CImuMonitorPolicy;

  this->InitializeMonitorWithZeroOffsets();

  // Note that in the pairs listed below the first IMU has always higher priority

  const std::array<CImuDataPair, 3> koImuDataPairs{
    CImuDataPair{
      NFusionLibCommon::SImuMeasurement{ 8.0F, -2.10F, 0.6F, -0.704F, -0.033F, 3.225F, 1000U, CImuMonitorPolicy::skeSensorId1_, true },
      NFusionLibCommon::SImuMeasurement{ 8.0F, -2.10F, 0.6F, -0.704F, -0.033F, 3.225F, 1000U, CImuMonitorPolicy::skeSensorId2_, true }
    },
    CImuDataPair{
      NFusionLibCommon::SImuMeasurement{ 4.22F, 5.70F, -2.80F, 1.407F, 0.133F, 0.004F, 2000U, CImuMonitorPolicy::skeSensorId1_, true },
      NFusionLibCommon::SImuMeasurement{ 4.22F, 5.70F, -2.80F, 1.407F, 0.133F, 0.004F, 2020U, CImuMonitorPolicy::skeSensorId3_, true }
    },
    CImuDataPair{
      NFusionLibCommon::SImuMeasurement{ -10.0F, -5.10F, 5.5F, 2.040F, 0.002F, 0.425F, 10001U, CImuMonitorPolicy::skeSensorId2_, true },
      NFusionLibCommon::SImuMeasurement{ -10.0F, -5.10F, 5.5F, 2.040F, 0.002F, 0.425F, 10030U, CImuMonitorPolicy::skeSensorId3_, true }
    }
  };

  NImuMonitorApi::SArrayLabeledByImuSignals::TLabeledArray<float> oSignalFaults{ 4.0F, -4.0F, 4.0F, -0.3F, 0.3F, -0.3F };

  for (auto& oPair : koImuDataPairs)
  {
    for (auto eLabelOfFaultySignal : TestFixture::skoSignalLabels_)
    {
      CRedundantInputData oInput;

      // We will add a fault to the first from the pair.
      auto oFirstImuData = oPair.first;
      this->SetImuSignalByLabel(TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(oPair.first, eLabelOfFaultySignal) + oSignalFaults[eLabelOfFaultySignal], eLabelOfFaultySignal, oFirstImuData);

      oInput.Set(oFirstImuData);
      oInput.Set(oPair.second);

      // Let the filtered decision variable grow.
      for (int iEpoch = 0; iEpoch < 400; ++iEpoch) // 2 seconds for 200Hz signals
      {
        this->opMonitor_->RedundancyMonitor(oInput);
      }

      NImuMonitorApi::COutputData oOutput = this->opMonitor_->RedundancyMonitor(oInput);

      for (auto eSignalToCheck : TestFixture::skoSignalLabels_)
      {
        EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

        if (eSignalToCheck == eLabelOfFaultySignal)
        {
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, TestFixture::EDetectionResult::eFailure);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, TestFixture::EIsolationResult::eUnavailable);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, (oPair.first.uTimestampUs_ + oPair.second.uTimestampUs_) / 2);
          EXPECT_FLOAT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, 0.5F * (TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(oPair.first, eSignalToCheck) + \
                                                                              TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(oPair.second, eSignalToCheck) + oSignalFaults[eLabelOfFaultySignal]) );
        }
        else
        {
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, TestFixture::EDetectionResult::eGood);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oPair.first.eSensorId_);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oPair.first.uTimestampUs_);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(oPair.first, eSignalToCheck));
        }
      }

      // Let the filtered decision variable to coverge back after a spike.
      for (int iEpoch = 0; iEpoch < 400; ++iEpoch) // 2 seconds for 200Hz signals
      {
        oInput.Set(oPair.first);
        oInput.Set(oPair.second);
        this->opMonitor_->RedundancyMonitor(oInput);
      }
    }
  }
}

/// ## Test design
///
/// The monitor is initialized. After the initialization the monitor receives sets of 3 valid and matching IMU measurements.
/// Several IMU signal value sets are checked.
/// 
/// ### Expected results
/// 
/// -# The monitor provides data from the primary IMU sensor.
/// -# For all IMU signals detection status is "good".
/// -# For all IMU signals isolation status is "invalid".
/// -# For all IMU signals isolated sensor ID is "unknown".
TYPED_TEST(CImuMonitorTypedTest, RedundancyMonitorThreeValidInputsNoFailure)
{
  this->InitializeMonitorWithZeroOffsets();

  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CImuMonitorPolicy = typename TestFixture::CImuMonitorPolicy;

  constexpr unsigned kuNumberOfEpochs = 3U;

  const std::array<NFusionLibCommon::SImuMeasurement, kuNumberOfEpochs> koImuInput_1{
      NFusionLibCommon::SImuMeasurement{ 0.0F, -1.4F, 6.2F, 0.04F, 0.533F, 1.00F, 10000U, CImuMonitorPolicy::skeSensorId1_, true },
      NFusionLibCommon::SImuMeasurement{ -2.5F, -2.10F, 7.6F, -3.0F, -2.33F, 0.225F, 121U, CImuMonitorPolicy::skeSensorId1_, true },
      NFusionLibCommon::SImuMeasurement{ -8.5F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F, 19U, CImuMonitorPolicy::skeSensorId1_, true }
  };

  const std::array<NFusionLibCommon::SImuMeasurement, kuNumberOfEpochs> koImuInput_2{
    NFusionLibCommon::SImuMeasurement{ 0.001F, -1.43F, 6.17F, 0.037F, 0.530F, 1.001F, 10000U, CImuMonitorPolicy::skeSensorId2_, true },
    NFusionLibCommon::SImuMeasurement{ -2.47F, -2.08F, 7.66F, -3.003F, -2.328F, 0.226F, 121U, CImuMonitorPolicy::skeSensorId2_, true },
    NFusionLibCommon::SImuMeasurement{ -8.43F, -0.03F, -0.01F, 0.002F, -0.003F, 1.005F, 19U, CImuMonitorPolicy::skeSensorId2_, true }
  };

  const std::array<NFusionLibCommon::SImuMeasurement, kuNumberOfEpochs> koImuInput_3{
    NFusionLibCommon::SImuMeasurement{ 0.0001F, -1.405F, 6.24F, 0.042F, 0.535F, 0.999F, 10000U, CImuMonitorPolicy::skeSensorId3_, true },
    NFusionLibCommon::SImuMeasurement{ -2.49F, -2.112F, 7.645F, -2.994F, -2.328F, 0.226F, 121U, CImuMonitorPolicy::skeSensorId3_, true },
    NFusionLibCommon::SImuMeasurement{ -8.56F, 0.023F, 0.032F, -0.005F, 0.0034F, 0.998F, 19U, CImuMonitorPolicy::skeSensorId3_, true }
  };

  for (unsigned uEpoch = 0U; uEpoch < kuNumberOfEpochs; ++uEpoch)
  {
    CRedundantInputData oInput;

    oInput.Set(koImuInput_1[uEpoch]);
    oInput.Set(koImuInput_2[uEpoch]);
    oInput.Set(koImuInput_3[uEpoch]);

    NImuMonitorApi::COutputData oOutput = this->opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : TestFixture::skoSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, TestFixture::EDetectionResult::eGood);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, koImuInput_1[uEpoch].eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, koImuInput_1[uEpoch].uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(koImuInput_1[uEpoch], eLabel));
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
    }
  }
}

/// ## Test design
/// 
/// We feed the sensor monitor with a stream of 3 matching redundant measurements. Failures are simulated for every IMU signal
/// sequentially. After an epoch with a failure there is a relaxation phase, in which the monitor receives matching measurements
/// again so that filtered decision variables converge back to normal. We create failure scenarios for all IMU signals and
/// all redundant sensors. Simulated failures shall be not less than 3x standard deviation of the worst IMU noise for
/// the given signal.
/// 
/// ### Expected output
/// 
/// The monitor shall successfully detect the simulated failures and correctly determine the faulty sensor. The monitor
/// shall provide IMU data from the non-faulty sensor with the highest priority. For the fault-free signals the monitor
/// shall perform as in the error-free case.
TYPED_TEST(CImuMonitorTypedTest, RedundancyMonitorThreeValidInputsOneFailure)
{
  constexpr unsigned kuNumberOfDifferentInputs = 3U;

  const std::array<NFusionLibCommon::SImuMeasurement, kuNumberOfDifferentInputs> koImuInputs{
      NFusionLibCommon::SImuMeasurement{ 1.0F, -1.2F, 6.0F, 0.04F, 0.533F, 1.00F, 33000U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SImuMeasurement{ 3.5F, -2.10F, 7.6F, -1.88F, -0.33F, 0.25F, 1021U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SImuMeasurement{ -1.5F, 0.3F, 2.0F, 0.1F, -1.0F, 1.88F, 192U, NFusionLibCommon::ESensorId::eUnknown, true }
  };

  NImuMonitorApi::SArrayLabeledByImuSignals::TLabeledArray<float> oSignalFaults{ 4.0F, -4.0F, 4.0F, -0.3F, 0.3F, -0.3F };

  std::array<NFusionLibCommon::ESensorId, 3> oFailedSensorIds{
    TestFixture::CImuMonitorPolicy::skeSensorId1_,
    TestFixture::CImuMonitorPolicy::skeSensorId2_,
    TestFixture::CImuMonitorPolicy::skeSensorId3_
  };

  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CImuMonitorPolicy = typename TestFixture::CImuMonitorPolicy;
  using ERedundantSensorLabels = CRedundantInputData::ERedundantSensorLabels;

  for (unsigned uInputIndex = 0U; uInputIndex < kuNumberOfDifferentInputs; ++uInputIndex)
  {
    for (NFusionLibCommon::ESensorId eFailedSensor : oFailedSensorIds)
    {
      // Prepare matching inputs
      CRedundantInputData oMatchingInput;

      auto oImuData1 = koImuInputs[uInputIndex];
      oImuData1.eSensorId_ = CImuMonitorPolicy::skeSensorId1_;

      auto oImuData2 = koImuInputs[uInputIndex];
      oImuData2.eSensorId_ = CImuMonitorPolicy::skeSensorId2_;

      auto oImuData3 = koImuInputs[uInputIndex];
      oImuData3.eSensorId_ = CImuMonitorPolicy::skeSensorId3_;

      oMatchingInput.Set(oImuData1);
      oMatchingInput.Set(oImuData2);
      oMatchingInput.Set(oImuData3);

      for (auto eFaultySignal : TestFixture::skoSignalLabels_)
      {
        // Simulate a failure of the desired sensor and signal
        auto oFailedImuData = oMatchingInput.Get(eFailedSensor);
        this->SetImuSignalByLabel(CImuMonitorPolicy::GetScalarSignalByLabel(oFailedImuData, eFaultySignal) + oSignalFaults[eFaultySignal], eFaultySignal, oFailedImuData);

        auto oFultyInput = oMatchingInput;
        oFultyInput.Set(oFailedImuData);

        // Let the filtered decision variable to grow.
        for (int iEpoch = 0; iEpoch < 400; ++iEpoch) // 2 seconds for 200Hz signals
        {
          this->opMonitor_->RedundancyMonitor(oFultyInput);
        }

        // Run the monitor and evaluate results
        NImuMonitorApi::COutputData oOutput = this->opMonitor_->RedundancyMonitor(oFultyInput);

        for (auto eSignalToCheck : TestFixture::skoSignalLabels_)
        {
          EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

          if (eSignalToCheck == eFaultySignal)
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eFailure);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, eFailedSensor);

            ERedundantSensorLabels eExpectedSensorId{ ERedundantSensorLabels::eSensor1 };

            if (CRedundantInputData::IndexOf(eFailedSensor) == ERedundantSensorLabels::eSensor1)
            {
              // We expect data from the secondary IMU when the primary sensor fails
              eExpectedSensorId = ERedundantSensorLabels::eSensor2;
            }

            auto oExpectedImuData = oMatchingInput.Get(eExpectedSensorId);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedImuData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedImuData.uTimestampUs_);
            EXPECT_FLOAT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CImuMonitorPolicy::GetScalarSignalByLabel(oExpectedImuData, eSignalToCheck));
          }
          else
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eInvalid);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);

            // We expect primary IMU
            auto oExpectedImuData = oMatchingInput.Get(ERedundantSensorLabels::eSensor1);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedImuData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedImuData.uTimestampUs_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CImuMonitorPolicy::GetScalarSignalByLabel(oExpectedImuData, eSignalToCheck));
          }
        }

        // Let the filtered decision variable to coverge back after a spike.
        for (int iEpoch = 0; iEpoch < 400; ++iEpoch) // 2 seconds for 200Hz signals
        {
          opMonitor_->RedundancyMonitor(oMatchingInput);
        }
      }
    }
  }
}

/// ## Test design
///
/// We feed the sensor monitor with a stream of 3 matching redundant measurements. Simultaneous failures ùà 2 ûóòûùêû
/// are simulated sequentially. After an epoch with failures there is a relaxation phase, in which the monitor receives matching
/// measurements again so that filtered decision variables converge back to normal. We create failure scenarios for all IMU signals and
/// all combinations of two simultaneous sensor failures. Simulated failures shall be not less than 3x standard deviation
/// of the worst IMU noise for the given signal.
///
/// ### Expected output
///
/// The monitor shall successfully detect the failures and fail to determine the faulty sensor. For the faulty signals,
/// the monitor shall provide an average of three redundant inputs. For the fault-free signals the monitor
/// shall perform as in the error-free case.
TYPED_TEST(CImuMonitorTypedTest, RedundancyMonitorThreeValidInputsTwoFailures)
{
  constexpr unsigned kuNumberOfDifferentInputs = 3U;

  const std::array<NFusionLibCommon::SImuMeasurement, kuNumberOfDifferentInputs> koImuInputs{
      NFusionLibCommon::SImuMeasurement{ -3.86F, 1.0F, 5.3F, 0.4F, -0.833F, -1.00F, 55000U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SImuMeasurement{ 7.7F, -2.0F, 7.6F, 4.3F, 0.0F, -0.75F, 2321U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SImuMeasurement{ 1.7F, 0.0F, 2.2F, 0.1F, -1.0F, 1.88F, 1292U, NFusionLibCommon::ESensorId::eUnknown, true }
  };

  NImuMonitorApi::SArrayLabeledByImuSignals::TLabeledArray<float> oSignalFaults{ 6.0F, -6.0F, 6.0F, -0.5F, 0.5F, -0.5F};

  std::array<NFusionLibCommon::ESensorId, 3> oNotFailedSensorIds{
    CImuMonitorPolicy::skeSensorId1_,
    CImuMonitorPolicy::skeSensorId2_,
    CImuMonitorPolicy::skeSensorId3_
  };

  using ERedundantImuLabels = CRedundantInputData::ERedundantSensorLabels;

  for (unsigned uInputIndex = 0U; uInputIndex < kuNumberOfDifferentInputs; ++uInputIndex)
  {
    std::array<NFusionLibCommon::SImuMeasurement, 3> oRedundantImuDataArray;

    // Set matching signals
    for (auto& orImuData : oRedundantImuDataArray)
    {
      orImuData = koImuInputs[uInputIndex];
    }

    oRedundantImuDataArray[0].eSensorId_ = CImuMonitorPolicy::skeSensorId1_;
    oRedundantImuDataArray[1].eSensorId_ = CImuMonitorPolicy::skeSensorId2_;
    oRedundantImuDataArray[2].eSensorId_ = CImuMonitorPolicy::skeSensorId3_;

    CRedundantInputData oMatchingInput;

    oMatchingInput.Set(oRedundantImuDataArray[0]);
    oMatchingInput.Set(oRedundantImuDataArray[1]);
    oMatchingInput.Set(oRedundantImuDataArray[2]);

    for (NFusionLibCommon::ESensorId eNotFailedSensor : oNotFailedSensorIds)
    {
      for (auto eFaultySignal : TestFixture::skoSignalLabels_)
      {
        auto oRedundantImuDataArrayWithFailures = oRedundantImuDataArray;

        // Add failures
        float fSign{ 1.0F };

        for (auto& orImuData : oRedundantImuDataArrayWithFailures)
        {
          if (orImuData.eSensorId_ != eNotFailedSensor)
          {
            this->SetImuSignalByLabel(TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(orImuData, eFaultySignal) + fSign * oSignalFaults[eFaultySignal], eFaultySignal, orImuData);
            fSign = -fSign;
          }
        }

        CRedundantInputData oInput;

        oInput.Set(oRedundantImuDataArrayWithFailures[0]);
        oInput.Set(oRedundantImuDataArrayWithFailures[1]);
        oInput.Set(oRedundantImuDataArrayWithFailures[2]);

        // Let the filtered decision grow
        for (int iEpoch = 0; iEpoch < 400; ++iEpoch) // 2 seconds for 200Hz signals
        {
          opMonitor_->RedundancyMonitor(oInput);
        }

        // Run the monitor and evaluate results
        NImuMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

        for (auto eSignalToCheck : skoSignalLabels_)
        {
          EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

          if (eSignalToCheck == eFaultySignal)
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eFailure);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eFailed);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, (oRedundantImuDataArrayWithFailures[0].uTimestampUs_ + \
                                                                        oRedundantImuDataArrayWithFailures[1].uTimestampUs_ + \
                                                                        oRedundantImuDataArrayWithFailures[2].uTimestampUs_) / 3);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, (TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(oRedundantImuDataArrayWithFailures[0], eSignalToCheck) + \
                                                                   TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(oRedundantImuDataArrayWithFailures[1], eSignalToCheck) + \
                                                                   TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(oRedundantImuDataArrayWithFailures[2], eSignalToCheck)) / 3.0F);
          }
          else
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eInvalid);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);

            // We expect primary IMU
            auto oExpectedImuData = oMatchingInput.Get(ERedundantSensorLabels::eSensor1);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedImuData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedImuData.uTimestampUs_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, TestFixture::CImuMonitorPolicy::GetScalarSignalByLabel(oExpectedImuData, eSignalToCheck));
          }
        }

        // Let the filtered decision variable to coverge back after a spike.
        for (int iEpoch = 0; iEpoch < 500; ++iEpoch) // 2.5 seconds for 200Hz signals
        {
          opMonitor_->RedundancyMonitor(oMatchingInput);
        }
      }
    }
  }
}
