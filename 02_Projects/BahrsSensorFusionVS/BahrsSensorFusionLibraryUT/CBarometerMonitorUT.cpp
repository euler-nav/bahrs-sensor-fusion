/// @file CBarometerMonitorUT.cpp
/// @brief Unit tests for the barometer monitor.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "CBarometerMonitor.h"

// Traits for BAHRS V2
struct SBaroMonitorTraitsBahrsV2
{
  using MonitorType = CBarometerMonitorBahrsV2;
  using PolicyType = CBarometerMonitorPolicyBahrsV2;
  static constexpr const char* kcpDebugCsv = "barometer_monitor_debug_output_bahrs_v2.csv";
};

// Traits for BAHRS V3
struct SBaroMonitorTraitsBahrsV3
{
  using MonitorType = CBarometerMonitorBahrsV3;
  using PolicyType = CBarometerMonitorPolicyBahrsV3;
  static constexpr const char* kcpDebugCsv = "barometer_monitor_debug_output_bahrs_v3.csv";
};

// Typed fixture
template <class Traits>
class CBarometerMonitorTypedTest : public ::testing::Test
{
protected:
  using CBarometerMonitor = typename Traits::MonitorType;
  using CBarometerMonitorPolicy = typename Traits::PolicyType;
  using COutputData = typename CBarometerMonitor::OutputData;
  using CRedundantInputData = typename CBarometerMonitor::RedundantInputData;

  static constexpr const char* skacDebugOutputFilename = Traits::kcpDebugCsv;

  void SetUp() override { opMonitor_ = new CBarometerMonitor{ skacDebugOutputFilename }; }
  void TearDown() override
  {
    if (nullptr != opMonitor_)
    {
      delete opMonitor_;
      opMonitor_ = nullptr;
    }
  }

  using EScalarSignals = typename COutputData::EScalarSignals;
  using EDetectionResult = typename COutputData::EDetectionResult;
  using EIsolationResult = typename COutputData::EIsolationResult;
  using ERedundantSensorLabels = NMonitorTypes::SRedundantSensorDataArrayTemplate::EnumType;

  void SetImuSignalByLabel(float fValue, EScalarSignals eSignal, typename CRedundantInputData::DataType& orMeasurement)
  {
    switch (eSignal)
    {
    case EScalarSignals::ePressure:
      orMeasurement.fPressure_ = fValue;
      break;
    default:
      assert(false);
      break;
    }
  }

  CBarometerMonitor* opMonitor_{ nullptr };
  const typename COutputData::SLabeledArrayStruct::CSensorLabels koSignalLabels_{ COutputData::SLabeledArrayStruct::GetSensorLabels() };
};

using BarometerMonitorTestTypes = ::testing::Types<SBaroMonitorTraitsBahrsV2, SBaroMonitorTraitsBahrsV3>;
TYPED_TEST_SUITE(CBarometerMonitorTypedTest, BarometerMonitorTestTypes);

/// @brief Verify that the monitor state getter works as expected.
TYPED_TEST(CBarometerMonitorTypedTest, GetState)
{
  using TestableMonitor = typename TestFixture::CBarometerMonitor;
  TestableMonitor oMonitor{ TestFixture::skacDebugOutputFilename };

  using EMonitorState = NMonitorTypes::EMonitorState;

  EXPECT_EQ(oMonitor.GetState(), EMonitorState::eRunning);
}

/// ## Test design
///
/// The monitor is properly initialized. Then it is called with not valid input from pressure sensors.
///
/// ### Expected result
///
/// All output signals are marked "invalid".
TYPED_TEST(CBarometerMonitorTypedTest, RedundancyMonitorNoValidInput)
{
  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CBarometerMonitorPolicy = typename TestFixture::CBarometerMonitorPolicy;

  CRedundantInputData oInput;
  auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);

  for (auto eLabel : this->koSignalLabels_)
  {
    EXPECT_FALSE(oOutput.GetSignal(eLabel).bValid_);
  }

  std::array<typename CRedundantInputData::DataType, 3> oMeasurements{
    typename CRedundantInputData::DataType{ 101340.0F, 1000U, CBarometerMonitorPolicy::skeSensorId1_, false },
    typename CRedundantInputData::DataType{ 101320.0F, 1100U, CBarometerMonitorPolicy::skeSensorId2_, false },
    typename CRedundantInputData::DataType{ 101346.0F, 3400119U, CBarometerMonitorPolicy::skeSensorId3_, false } };

  oInput.Set(oMeasurements[0]);
  oInput.Set(oMeasurements[1]);
  oInput.Set(oMeasurements[2]);

  oOutput = this->opMonitor_->RedundancyMonitor(oInput);

  for (auto eLabel : this->koSignalLabels_)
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
/// -# The monitor provides the received pressure data to the output interface.
/// -# Detection status is "unavailable".
/// -# Isolation status is "invalid".
/// -# Isolated sensor ID is "unknown".
TYPED_TEST(CBarometerMonitorTypedTest, RedundancyMonitorOneValidInput)
{
  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CBarometerMonitorPolicy = typename TestFixture::CBarometerMonitorPolicy;

  std::array<typename CRedundantInputData::DataType, 3> oMeasurements{
    typename CRedundantInputData::DataType{ 95678.4F, 1000U, CBarometerMonitorPolicy::skeSensorId1_, true },
    typename CRedundantInputData::DataType{ 95679.4F, 1100U, CBarometerMonitorPolicy::skeSensorId2_, true },
    typename CRedundantInputData::DataType{ 95660.9F, 3400119U, CBarometerMonitorPolicy::skeSensorId3_, true } };


  for (auto& oSingleMeasurement : oMeasurements)
  {
    CRedundantInputData oInput;

    oInput.Set(oSingleMeasurement);

    auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : this->koSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, TestFixture::EDetectionResult::eUnavailable);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, oSingleMeasurement.eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, oSingleMeasurement.uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(oSingleMeasurement, eLabel));
    }
  }
}

/// ## Test design
///
/// The monitor is properly initialized. Before the redundancy-based check is triggered, the monitor
/// receives a pair of matching pressure measurements originating from two different sensors. The test shall include all
/// possible combinations of 2 IMU sensors.
///
/// ### Expected result
///
/// -# The monitor provides data of the barometer that has got higher priority, all the signals are valid.
/// -# Fault detection status is "good".
/// -# Fault isolation status is "invalid".
/// -# Isolated sensor ID is "unknown".
TYPED_TEST(CBarometerMonitorTypedTest, RedundancyMonitorTwoValidInputsNoFailure)
{
  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CBarometerMonitorPolicy = typename TestFixture::CBarometerMonitorPolicy;
  using CInputDataPair = std::pair<typename CRedundantInputData::DataType, typename CRedundantInputData::DataType>;

  const std::array<CInputDataPair, 3> koInputDataPairs{
    CInputDataPair{
      typename CRedundantInputData::DataType{ 98732.8F, 1000U, CBarometerMonitorPolicy::skeSensorId1_, true },
      typename CRedundantInputData::DataType{ 98732.2F, 1000U, CBarometerMonitorPolicy::skeSensorId2_, true }
    },
    CInputDataPair{
      typename CRedundantInputData::DataType{ 98832.2F, 41050U, CBarometerMonitorPolicy::skeSensorId1_, true },
      typename CRedundantInputData::DataType{ 98802.77F, 42020U, CBarometerMonitorPolicy::skeSensorId3_, true }
    },
    CInputDataPair{
      typename CRedundantInputData::DataType{ 98914.52F, 81401U, CBarometerMonitorPolicy::skeSensorId2_, true },
      typename CRedundantInputData::DataType{ 98945.07F, 83030U, CBarometerMonitorPolicy::skeSensorId3_, true }
    }
  };

  for (const auto& oPair : koInputDataPairs)
  {
    CRedundantInputData oInput;
    oInput.Set(oPair.first);
    oInput.Set(oPair.second);

    auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : this->koSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, TestFixture::EDetectionResult::eGood);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, oPair.first.eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, oPair.first.uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(oPair.first, eLabel));
    }
  }
}

/// ## Test design
///
/// The monitor is properly initialized. Before the redundancy-based check is triggered, the monitor
/// receives a pair of non-matching pressure measurements that are marked valid and originate from two different sensors.
/// After initialization the monitor shall receive inputs with 2 valid pressure measurements for 2 seconds, so that
/// the low-pass filtered decision variable stabilizes.
/// More than 1 pressure measurement value set is checked. Different pressure sensor pairs need to be used as input.
///
/// ### Expected results
///
/// -# Error-free pressure signal is provided, marked valid, with detection status "good", isolation status "invalid".
/// -# Error-free pressure signal originates from the barometer with the higher priority.
/// -# Simulated pressure signal failures are detected correctly.
/// -# Detection status of the faulty signal is "failure".
/// -# Isolation status of the faulty sensor is "unavailable".
/// -# Isolated sensor ID is "unknown".
/// -# The provided pressure data (for the faulty signal) is the mean value of the two inputs.
/// -# Sensor ID of the faulty pressure signal is "unknown".
TYPED_TEST(CBarometerMonitorTypedTest, RedundancyMonitorTwoValidInputsWithFailure)
{
  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CBarometerMonitorPolicy = typename TestFixture::CBarometerMonitorPolicy;
  using CInputDataPair = std::pair<typename CRedundantInputData::DataType, typename CRedundantInputData::DataType>;

  // Note that in the pairs listed below the first sensor has always higher priority
  const std::array<CInputDataPair, 3> koInputDataPairs{
    CInputDataPair{
      typename CRedundantInputData::DataType{ 87554.45F, 1000U, CBarometerMonitorPolicy::skeSensorId1_, true },
      typename CRedundantInputData::DataType{ 87554.45F, 1000U, CBarometerMonitorPolicy::skeSensorId2_, true }
    },
    CInputDataPair{
      typename CRedundantInputData::DataType{ 87354.67F, 2000U, CBarometerMonitorPolicy::skeSensorId1_, true },
      typename CRedundantInputData::DataType{ 87344.67F, 2020U, CBarometerMonitorPolicy::skeSensorId3_, true }
    },
    CInputDataPair{
      typename CRedundantInputData::DataType{ 87224.311F, 10001U, CBarometerMonitorPolicy::skeSensorId2_, true },
      typename CRedundantInputData::DataType{ 87200.311F, 10030U, CBarometerMonitorPolicy::skeSensorId3_, true }
    }
  };

  NBaroMonitorApi::SArrayLabeledByPressureSignal::TLabeledArray<float> oSignalFaults{ 300.0F };

  for (auto& oPair : koInputDataPairs)
  {
    for (auto eLabelOfFaultySignal : this->koSignalLabels_)
    {
      CRedundantInputData oInput;

      // We will add a fault to the first from the pair.
      auto oFirstInputData = oPair.first;
      this->SetImuSignalByLabel(TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(oPair.first, eLabelOfFaultySignal) + oSignalFaults[eLabelOfFaultySignal], eLabelOfFaultySignal, oFirstInputData);

      oInput.Set(oFirstInputData);
      oInput.Set(oPair.second);

      // Let the low-passed decision variable grow
      for (int iEpoch = 0; iEpoch < 50; ++iEpoch) // 2 seconds for 25Hz signals
      {
        this->opMonitor_->RedundancyMonitor(oInput);
      }

      auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);

      for (auto eSignalToCheck : this->koSignalLabels_)
      {
        EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

        if (eSignalToCheck == eLabelOfFaultySignal)
        {
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, TestFixture::EDetectionResult::eFailure);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, TestFixture::EIsolationResult::eUnavailable);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, (oPair.first.uTimestampUs_ + oPair.second.uTimestampUs_) / 2);
          EXPECT_FLOAT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, 0.5F * (TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(oPair.first, eSignalToCheck) +
                                                                              TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(oPair.second, eSignalToCheck) + oSignalFaults[eLabelOfFaultySignal]));
        }
        else
        {
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, TestFixture::EDetectionResult::eGood);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oPair.first.eSensorId_);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oPair.first.uTimestampUs_);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(oPair.first, eSignalToCheck));
        }
      }

      // Let the filtered decision variable to converge back after a spike.
      for (int iEpoch = 0; iEpoch < 55; ++iEpoch) // 2 seconds for 25Hz signals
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
/// The monitor is initialized. After the initialization the monitor receives sets of 3 valid and matching pressure measurements.
/// Several pressure signal value sets are checked.
///
/// ### Expected results
///
/// -# The monitor provides data from the primary barometer.
/// -# Pressure signal detection status is "good".
/// -# Pressure signal isolation status is "invalid".
/// -# Isolated sensor ID is "unknown".
TYPED_TEST(CBarometerMonitorTypedTest, RedundancyMonitorThreeValidInputsNoFailure)
{
  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CBarometerMonitorPolicy = typename TestFixture::CBarometerMonitorPolicy;

  constexpr unsigned kuNumberOfEpochs = 3U;

  const std::array<typename CRedundantInputData::DataType, kuNumberOfEpochs> koInputSensor1{
      typename CRedundantInputData::DataType{ 99573.1F, 10000U, CBarometerMonitorPolicy::skeSensorId1_, true },
      typename CRedundantInputData::DataType{ 122000.0F, 121U, CBarometerMonitorPolicy::skeSensorId1_, true },
      typename CRedundantInputData::DataType{ 100000.0F, 19U, CBarometerMonitorPolicy::skeSensorId1_, true }
  };

  const std::array<typename CRedundantInputData::DataType, kuNumberOfEpochs> koInputSensor2{
    typename CRedundantInputData::DataType{  99573.58F, 10000U, CBarometerMonitorPolicy::skeSensorId2_, true },
    typename CRedundantInputData::DataType{ 121999.87F, 121U, CBarometerMonitorPolicy::skeSensorId2_, true },
    typename CRedundantInputData::DataType{ 100000.64F, 19U, CBarometerMonitorPolicy::skeSensorId2_, true }
  };

  const std::array<typename CRedundantInputData::DataType, kuNumberOfEpochs> koInputSensor3{
    typename CRedundantInputData::DataType{  99573.022F, 10000U, CBarometerMonitorPolicy::skeSensorId3_, true },
    typename CRedundantInputData::DataType{ 121999.7F, 121U, CBarometerMonitorPolicy::skeSensorId3_, true },
    typename CRedundantInputData::DataType{ 100001.0F, 19U, CBarometerMonitorPolicy::skeSensorId3_, true }
  };

  for (unsigned uEpoch = 0U; uEpoch < kuNumberOfEpochs; ++uEpoch)
  {
    CRedundantInputData oInput;

    oInput.Set(koInputSensor1[uEpoch]);
    oInput.Set(koInputSensor2[uEpoch]);
    oInput.Set(koInputSensor3[uEpoch]);

    auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : this->koSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, TestFixture::EDetectionResult::eGood);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, koInputSensor1[uEpoch].eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, koInputSensor1[uEpoch].uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(koInputSensor1[uEpoch], eLabel));
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
    }
  }
}

/// ## Test design
///
/// We feed the sensor monitor with a stream of 3 matching redundant measurements. After an epoch with a failure there is a relaxation phase,
/// in which the monitor receives matching measurements again so that filtered decision variables converge back to normal.
/// We create failure scenarios for all redundant sensors. Simulated failures shall be not less than 3x standard deviation of the worst sensor noise for
/// the given signal.
///
/// ### Expected output
///
/// The monitor shall successfully detect the simulated failures and correctly determine the faulty sensor. The monitor
/// shall provide pressure data from the non-faulty sensor with the highest priority. For the fault-free signals the monitor
/// shall perform as in the error-free case.
TYPED_TEST(CBarometerMonitorTypedTest, RedundancyMonitorThreeValidInputsOneFailure)
{
  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CBarometerMonitorPolicy = typename TestFixture::CBarometerMonitorPolicy;
  using ERedundantSensorLabels = typename TestFixture::ERedundantSensorLabels;

  constexpr unsigned kuNumberOfDifferentInputs = 3U;

  const std::array<typename CRedundantInputData::DataType, kuNumberOfDifferentInputs> koInputs{
      typename CRedundantInputData::DataType{ 89628.0F, 33000U, NFusionLibCommon::ESensorId::eUnknown, true },
      typename CRedundantInputData::DataType{ 90628.3F, 1021U, NFusionLibCommon::ESensorId::eUnknown, true },
      typename CRedundantInputData::DataType{ 109870.255F, 192U, NFusionLibCommon::ESensorId::eUnknown, true }
  };

  NBaroMonitorApi::SArrayLabeledByPressureSignal::TLabeledArray<float> oSignalFaults{ -300.0F };

  std::array<NFusionLibCommon::ESensorId, 3> oFailedSensorIds{
    CBarometerMonitorPolicy::skeSensorId1_,
    CBarometerMonitorPolicy::skeSensorId2_,
    CBarometerMonitorPolicy::skeSensorId3_
  };

  for (unsigned uInputIndex = 0U; uInputIndex < kuNumberOfDifferentInputs; ++uInputIndex)
  {
    for (NFusionLibCommon::ESensorId eFailedSensor : oFailedSensorIds)
    {
      // Prepare matching inputs
      CRedundantInputData oMatchingInput;

      auto oInputData1 = koInputs[uInputIndex];
      oInputData1.eSensorId_ = CBarometerMonitorPolicy::skeSensorId1_;

      auto oInputData2 = koInputs[uInputIndex];
      oInputData2.eSensorId_ = CBarometerMonitorPolicy::skeSensorId2_;

      auto oInputData3 = koInputs[uInputIndex];
      oInputData3.eSensorId_ = CBarometerMonitorPolicy::skeSensorId3_;

      oMatchingInput.Set(oInputData1);
      oMatchingInput.Set(oInputData2);
      oMatchingInput.Set(oInputData3);

      for (auto eFaultySignal : this->koSignalLabels_)
      {
        // Simulate a failure of the desired sensor and signal
        auto oFailedImuData = oMatchingInput.Get(eFailedSensor);
        this->SetImuSignalByLabel(CBarometerMonitorPolicy::GetScalarSignalByLabel(oFailedImuData, eFaultySignal) + oSignalFaults[eFaultySignal], eFaultySignal, oFailedImuData);

        auto oFultyInput = oMatchingInput;
        oFultyInput.Set(oFailedImuData);

        // Let the low-passed decision variable grow
        for (int iEpoch = 0; iEpoch < 50; ++iEpoch) // 2 seconds for 25Hz signals
        {
          this->opMonitor_->RedundancyMonitor(oFultyInput);
        }

        // Run the monitor and evaluate results
        auto oOutput = this->opMonitor_->RedundancyMonitor(oFultyInput);

        for (auto eSignalToCheck : this->koSignalLabels_)
        {
          EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

          if (eSignalToCheck == eFaultySignal)
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, TestFixture::EDetectionResult::eFailure);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, TestFixture::EIsolationResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, eFailedSensor);

            ERedundantSensorLabels eExpectedSensorId{ ERedundantSensorLabels::eSensor1 };

            if (CRedundantInputData::IndexOf(eFailedSensor) == ERedundantSensorLabels::eSensor1)
            {
              // We expect data from the secondary sensor when the primary sensor fails
              eExpectedSensorId = ERedundantSensorLabels::eSensor2;
            }

            auto oExpectedImuData = oMatchingInput.Get(eExpectedSensorId);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedImuData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedImuData.uTimestampUs_);
            EXPECT_FLOAT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CBarometerMonitorPolicy::GetScalarSignalByLabel(oExpectedImuData, eSignalToCheck));
          }
          else
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, TestFixture::EDetectionResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);

            // We expect primary sensor
            auto oExpectedImuData = oMatchingInput.Get(ERedundantSensorLabels::eSensor1);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedImuData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedImuData.uTimestampUs_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CBarometerMonitorPolicy::GetScalarSignalByLabel(oExpectedImuData, eSignalToCheck));
          }
        }

        // Relaxation phase
        for (int iEpoch = 0; iEpoch < 55; ++iEpoch) // 2 seconds for 25Hz signals
        {
          this->opMonitor_->RedundancyMonitor(oMatchingInput);
        }
      }
    }
  }
}

/// ## Test design
///
/// We feed the sensor monitor with a stream of 3 matching redundant measurements. Simultaneous failures of 2 sensors
/// are simulated sequentially. After an epoch with failures there is a relaxation phase, in which the monitor receives matching
/// measurements again so that filtered decision variables converge back to normal. We create failure scenarios for
/// all combinations of two simultaneous sensor failures. Simulated failures shall be not less than 3x standard deviation
/// of the worst sensor noise for the given signal.
///
/// ### Expected output
///
/// The monitor shall successfully detect the failures and fail to determine the faulty sensor. For the faulty signals,
/// the monitor shall provide an average of three redundant inputs. For the fault-free signals the monitor
/// shall perform as in the error-free case.
TYPED_TEST(CBarometerMonitorTypedTest, RedundancyMonitorThreeValidInputsTwoFailures)
{
  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CBarometerMonitorPolicy = typename TestFixture::CBarometerMonitorPolicy;

  constexpr unsigned kuNumberOfDifferentInputs = 3U;

  const std::array<typename CRedundantInputData::DataType, kuNumberOfDifferentInputs> koInputs{
      typename CRedundantInputData::DataType{ 91320.0F, 55000U, NFusionLibCommon::ESensorId::eUnknown, true },
      typename CRedundantInputData::DataType{ 94304.12F, 2321U, NFusionLibCommon::ESensorId::eUnknown, true },
      typename CRedundantInputData::DataType{ 97025.75F, 1292U, NFusionLibCommon::ESensorId::eUnknown, true }
  };

  NBaroMonitorApi::SArrayLabeledByPressureSignal::TLabeledArray<float> oSignalFaults{ 800.0F };

  std::array<NFusionLibCommon::ESensorId, 3> oNotFailedSensorIds{
    CBarometerMonitorPolicy::skeSensorId1_,
    CBarometerMonitorPolicy::skeSensorId2_,
    CBarometerMonitorPolicy::skeSensorId3_
  };

  for (unsigned uInputIndex = 0U; uInputIndex < kuNumberOfDifferentInputs; ++uInputIndex)
  {
    std::array<typename CRedundantInputData::DataType, 3> oRedundantInputDataArray;

    // Set matching signals
    for (auto& orSingleSensorData : oRedundantInputDataArray)
    {
      orSingleSensorData = koInputs[uInputIndex];
    }

    oRedundantInputDataArray[0].eSensorId_ = CBarometerMonitorPolicy::skeSensorId1_;
    oRedundantInputDataArray[1].eSensorId_ = CBarometerMonitorPolicy::skeSensorId2_;
    oRedundantInputDataArray[2].eSensorId_ = CBarometerMonitorPolicy::skeSensorId3_;

    CRedundantInputData oMatchingInput;

    oMatchingInput.Set(oRedundantInputDataArray[0]);
    oMatchingInput.Set(oRedundantInputDataArray[1]);
    oMatchingInput.Set(oRedundantInputDataArray[2]);

    for (NFusionLibCommon::ESensorId eNotFailedSensor : oNotFailedSensorIds)
    {
      for (auto eFaultySignal : this->koSignalLabels_)
      {
        auto oRedundantSensorDataArrayWithFailures = oRedundantInputDataArray;

        // Add failures
        float fSign{ 1.0F };

        for (auto& orSingleSensorData : oRedundantSensorDataArrayWithFailures)
        {
          if (orSingleSensorData.eSensorId_ != eNotFailedSensor)
          {
            this->SetImuSignalByLabel(TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(orSingleSensorData, eFaultySignal) + fSign * oSignalFaults[eFaultySignal], eFaultySignal, orSingleSensorData);
            fSign = -fSign;
          }
        }

        CRedundantInputData oInput;

        oInput.Set(oRedundantSensorDataArrayWithFailures[0]);
        oInput.Set(oRedundantSensorDataArrayWithFailures[1]);
        oInput.Set(oRedundantSensorDataArrayWithFailures[2]);

        // Let the low-passed decsion variable grow
        for (int iEpoch = 0; iEpoch < 50; ++iEpoch) // 2 seconds for 25Hz signals
        {
          this->opMonitor_->RedundancyMonitor(oInput);
        }

        // Run the monitor and evaluate results
        auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);

        for (auto eSignalToCheck : this->koSignalLabels_)
        {
          EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

          if (eSignalToCheck == eFaultySignal)
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, TestFixture::EDetectionResult::eFailure);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, TestFixture::EIsolationResult::eFailed);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, (oRedundantSensorDataArrayWithFailures[0].uTimestampUs_ +
                                                                        oRedundantSensorDataArrayWithFailures[1].uTimestampUs_ +
                                                                        oRedundantSensorDataArrayWithFailures[2].uTimestampUs_) / 3);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, (TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(oRedundantSensorDataArrayWithFailures[0], eSignalToCheck) +
                                                                   TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(oRedundantSensorDataArrayWithFailures[1], eSignalToCheck) +
                                                                   TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(oRedundantSensorDataArrayWithFailures[2], eSignalToCheck)) / 3.0F);
          }
          else
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, TestFixture::EDetectionResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);

            // We expect primary IMU
            auto oExpectedImuData = oMatchingInput.Get(ERedundantSensorLabels::eSensor1);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedImuData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedImuData.uTimestampUs_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, TestFixture::CBarometerMonitorPolicy::GetScalarSignalByLabel(oExpectedImuData, eSignalToCheck));
          }
        }

        // Let the filtered decision variable to coverge back after a spike.
        for (int iEpoch = 0; iEpoch < 55; ++iEpoch) // 2.5 seconds for 25Hz signals
        {
          this->opMonitor_->RedundancyMonitor(oMatchingInput);
        }
      }
    }
  }
}

