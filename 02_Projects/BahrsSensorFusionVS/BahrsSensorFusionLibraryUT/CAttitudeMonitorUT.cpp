/// @file CAttitudeMonitorUT.cpp
/// @brief Unit tests for the class CAttitudeMonitor monitor.
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "CAttitudeMonitor.h"
#include "NavigationUtilities.h"

class CAttitudeMonitorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    opMonitor_ = new CAttitudeMonitor;
  }

  void TearDown() override
  {
    if (nullptr != opMonitor_)
    {
      delete opMonitor_;
    }
  }

  using EScalarSignals = NAttitudeMonitorApi::COutputData::EScalarSignals;
  using EDetectionResult = NAttitudeMonitorApi::COutputData::EDetectionResult;
  using EIsolationResult = NAttitudeMonitorApi::COutputData::EIsolationResult;
  using ERedundantSensorLabels = NMonitorTypes::SRedundantSensorDataArrayTemplate::EnumType;

  void SetAttitudeSignalByLabel(float fValue, EScalarSignals eSignal, NFusionLibCommon::SAttitudeOutputData& orMeasurement)
  {
    switch (eSignal)
    {
    case EScalarSignals::eRoll:
      orMeasurement.fRoll_ = fValue;
      break;
    case EScalarSignals::ePitch:
      orMeasurement.fPitch_ = fValue;
      break;
    default:
      assert(false);
      break;
    }
  }

  auto preprocessInputData(const CAttitudeMonitor& korMonitor, const NAttitudeMonitorApi::CRedundantInputData& korInput) const
  {
    return korMonitor.preprocessInputData(korInput);
  }

  static constexpr std::array<EScalarSignals, 2> skoSignalLabels_{ EScalarSignals::eRoll, EScalarSignals::ePitch };
  static constexpr auto skfPitchThreshold_{ CAttitudeMonitor::skfPitchThreshold_ };
  CAttitudeMonitor* opMonitor_{ nullptr };
};

/// @brief Verify that the monitor state getter works as expected.
TEST_F(CAttitudeMonitorTest, GetState)
{
  CAttitudeMonitor oAttitudeMonitor;
  EXPECT_EQ(oAttitudeMonitor.GetState(), NMonitorTypes::EMonitorState::eRunning);
}

/// ## Test design
///
/// The monitor is properly initialized. Then it is called with no valid input from attitude sensors.
///
/// ### Expected result
///
/// All output signals are marked "invalid".
TEST_F(CAttitudeMonitorTest, RedundancyMonitorNoValidInput)
{
  NAttitudeMonitorApi::CRedundantInputData oInput;
  NAttitudeMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

  for (auto eLabel : skoSignalLabels_)
  {
    EXPECT_FALSE(oOutput.GetSignal(eLabel).bValid_);
  }

  std::array<NFusionLibCommon::SAttitudeOutputData, 3> oAttitudeMeasurements{
    NFusionLibCommon::SAttitudeOutputData{ 0.0F, 0.0F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter1, false },
    NFusionLibCommon::SAttitudeOutputData{ 0.04F, -0.2F, 1100U, NFusionLibCommon::ESensorId::eBahrsFilter2, false },
    NFusionLibCommon::SAttitudeOutputData{ -0.088F, 0.015F, 1200U, NFusionLibCommon::ESensorId::eBahrsFilter3, false } };

  oInput.Set(oAttitudeMeasurements[0]);
  oInput.Set(oAttitudeMeasurements[1]);
  oInput.Set(oAttitudeMeasurements[2]);

  oOutput = opMonitor_->RedundancyMonitor(oInput);

  for (auto eLabel : skoSignalLabels_)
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
/// -# The monitor provides the received attitude data to the output interface.
/// -# Detection status is "unavailable" for all Attitude signals.
/// -# Isolation status is "invalid" for all Attitude signals.
/// -# Isolated sensor ID is "unknown" for all Attitude signals.
TEST_F(CAttitudeMonitorTest, RedundancyMonitorOneValidInput)
{
  std::array<NFusionLibCommon::SAttitudeOutputData, 3> oAttitudeMeasurements{
    NFusionLibCommon::SAttitudeOutputData{ 0.1F, 0.5F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
    NFusionLibCommon::SAttitudeOutputData{ 1.5F, -0.99F, 1100U, NFusionLibCommon::ESensorId::eBahrsFilter2, true },
    NFusionLibCommon::SAttitudeOutputData{ 2.3F, 1.25F, 1200U, NFusionLibCommon::ESensorId::eBahrsFilter3, true } };


  for (auto& oAttitudeData : oAttitudeMeasurements)
  {
    NAttitudeMonitorApi::CRedundantInputData oInput;

    oInput.Set(oAttitudeData);

    NAttitudeMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : skoSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, EDetectionResult::eUnavailable);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, oAttitudeData.eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, oAttitudeData.uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, CAttitudeMonitorPolicy::GetScalarSignalByLabel(oAttitudeData, eLabel));
    }
  }
}

/// ## Test design
///
/// The monitor is properly initialized. Before the redundancy-based check is triggered, the monitor
/// receives a pair of matching attitude measurements originating from two different sensors. The test shall include all
/// possible combinations of two attitude sensors.
///
/// ### Expected result
///
/// -# The monitor provides data of the attitude sensor that has got higher priority, all the signals are valid.
/// -# Fault detection status is "good".
/// -# Fault isolation status is "invalid".
/// -# Isolated sensor ID is "unknown".
TEST_F(CAttitudeMonitorTest, RedundancyMonitorTwoValidInputsNoFailure)
{
  using CAttitudeDataPair = std::pair<NFusionLibCommon::SAttitudeOutputData, NFusionLibCommon::SAttitudeOutputData>;

  const std::array<CAttitudeDataPair, 3> koAttitudeDataPairs{
    CAttitudeDataPair{
      NFusionLibCommon::SAttitudeOutputData{ 0.5F, 0.7F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
      NFusionLibCommon::SAttitudeOutputData{ 0.495F, 0.71F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true }
    },
    CAttitudeDataPair{
      NFusionLibCommon::SAttitudeOutputData{ -1.0F, 0.0F, 2000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
      NFusionLibCommon::SAttitudeOutputData{ -0.982F, -0.003F, 2020U, NFusionLibCommon::ESensorId::eBahrsFilter3, true }
    },
    CAttitudeDataPair{
      NFusionLibCommon::SAttitudeOutputData{ 2.1F, 0.67F, 3000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true },
      NFusionLibCommon::SAttitudeOutputData{ 2.088F, 0.684F, 3030U, NFusionLibCommon::ESensorId::eBahrsFilter3, true }
    }
  };

  for (const auto& oPair : koAttitudeDataPairs)
  {
    NAttitudeMonitorApi::CRedundantInputData oInput;
    oInput.Set(oPair.first);
    oInput.Set(oPair.second);

    NAttitudeMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : skoSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, EDetectionResult::eGood);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, oPair.first.eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, oPair.first.uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, CAttitudeMonitorPolicy::GetScalarSignalByLabel(oPair.first, eLabel));
    }
  }
}

/// ## Test design
///
/// The monitor is properly initialized. Before the redundancy-based check is triggered, the monitor
/// receives a pair of non-matching attitude measurements that are marked valid and originate from two different sensors.
/// After initialization the monitor shall receive inputs with 2 valid attitude measurements for 2 seconds, so that
/// the low-pass filtered decision variable stabilizes. Failures are simulated on all attitude signals sequentially.
/// More than 1 attitude measurement value set is checked. Different attitude sensor pairs need to be used as input.
///
/// ### Expected results
///
/// -# Error-free attitude signals are provided, marked valid, with detection status "good", isolation status "invalid".
/// -# Error-free attitude signals originate from the attitude sensor with the higher priority.
/// -# Simulated attitude signal failures are detected correctly.
/// -# Detection status of the faulty signal is "failure".
/// -# Isolation status of the faulty sensor is "unavailable".
/// -# Isolated sensor ID is "unknown" for all signals.
/// -# The provided attitude data (for the faulty signal) is the mean value of the two inputs.
/// -# Sensor ID of the faulty attitude signal is "unknown".
TEST_F(CAttitudeMonitorTest, RedundancyMonitorTwoValidInputsWithFailure)
{
  using CAttitudeDataPair = std::pair<NFusionLibCommon::SAttitudeOutputData, NFusionLibCommon::SAttitudeOutputData>;

  const std::array<CAttitudeDataPair, 3> koAttitudeDataPairs{
    CAttitudeDataPair{
      NFusionLibCommon::SAttitudeOutputData{ 0.7F, -1.0F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
      NFusionLibCommon::SAttitudeOutputData{ 0.7F, -1.0F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true }
    },
    CAttitudeDataPair{
      NFusionLibCommon::SAttitudeOutputData{ 0.01F, -0.011F, 2000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
      NFusionLibCommon::SAttitudeOutputData{ 0.01F, -0.011F, 2020U, NFusionLibCommon::ESensorId::eBahrsFilter3, true }
    },
    CAttitudeDataPair{
      NFusionLibCommon::SAttitudeOutputData{ -3.0F, -1.1F, 3000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true },
      NFusionLibCommon::SAttitudeOutputData{ -3.0F, -1.1F, 3030U, NFusionLibCommon::ESensorId::eBahrsFilter3, true }
    }
  };

  // We choose 4x standard deviation of the noisiest sensor
  NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::TLabeledArray<float> oSignalFaults{ 0.12F, -0.12F };

  for (auto& oPair : koAttitudeDataPairs)
  {
    for (auto eLabelOfFaultySignal : skoSignalLabels_)
    {
      NAttitudeMonitorApi::CRedundantInputData oInput;

      // We will add a fault to the first from the pair.
      auto oFirstAttitudeData = oPair.first;
      SetAttitudeSignalByLabel(CAttitudeMonitorPolicy::GetScalarSignalByLabel(oPair.first, eLabelOfFaultySignal) + oSignalFaults[eLabelOfFaultySignal], eLabelOfFaultySignal, oFirstAttitudeData);

      oInput.Set(oFirstAttitudeData);
      oInput.Set(oPair.second);

      NAttitudeMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

      for (auto eSignalToCheck : skoSignalLabels_)
      {
        EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

        if (eSignalToCheck == eLabelOfFaultySignal)
        {
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eFailure);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eUnavailable);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, (oPair.first.uTimestampUs_ + oPair.second.uTimestampUs_) / 2);
          EXPECT_FLOAT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, 0.5F * (CAttitudeMonitorPolicy::GetScalarSignalByLabel(oPair.first, eSignalToCheck) + \
            CAttitudeMonitorPolicy::GetScalarSignalByLabel(oPair.second, eSignalToCheck) + oSignalFaults[eLabelOfFaultySignal]));
        }
        else
        {
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eGood);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eInvalid);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oPair.first.eSensorId_);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oPair.first.uTimestampUs_);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CAttitudeMonitorPolicy::GetScalarSignalByLabel(oPair.first, eSignalToCheck));
        }
      }
    }
  }
}

/// ## Test design
///
/// The monitor is initialized. After the initialization the monitor receives sets of 3 valid and matching attitude measurements.
/// Several Attitude signal value sets are checked.
///
/// ### Expected results
///
/// -# The monitor provides data from the primary attitude sensor.
/// -# For all attitude signals detection status is "good".
/// -# For all attitude signals isolation status is "invalid".
/// -# For all attitude signals isolated sensor ID is "unknown".
TEST_F(CAttitudeMonitorTest, RedundancyMonitorThreeValidInputsNoFailure)
{
  constexpr unsigned kuNumberOfEpochs = 3U;

  const std::array<NFusionLibCommon::SAttitudeOutputData, kuNumberOfEpochs> koAttitudeInput_1{
    NFusionLibCommon::SAttitudeOutputData{ -0.75F, 1.1F, 10000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true},
    NFusionLibCommon::SAttitudeOutputData{ 0.33F, -0.86F, 121U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
    NFusionLibCommon::SAttitudeOutputData{ 2.66F, -0.3F, 19U, NFusionLibCommon::ESensorId::eBahrsFilter1, true }
  };

  const std::array<NFusionLibCommon::SAttitudeOutputData, kuNumberOfEpochs> koAttitudeInput_2{
    NFusionLibCommon::SAttitudeOutputData{ -0.755F, 1.097F, 10000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true},
    NFusionLibCommon::SAttitudeOutputData{ 0.343F, -0.8678F, 121U, NFusionLibCommon::ESensorId::eBahrsFilter2, true },
    NFusionLibCommon::SAttitudeOutputData{ 2.671F, -0.301F, 19U, NFusionLibCommon::ESensorId::eBahrsFilter2, true }
  };

  const std::array<NFusionLibCommon::SAttitudeOutputData, kuNumberOfEpochs> koAttitudeInput_3{
    NFusionLibCommon::SAttitudeOutputData{ -0.74F, 1.087F, 10000U, NFusionLibCommon::ESensorId::eBahrsFilter3, true},
    NFusionLibCommon::SAttitudeOutputData{ 0.322F, -0.847F, 121U, NFusionLibCommon::ESensorId::eBahrsFilter3, true },
    NFusionLibCommon::SAttitudeOutputData{ 2.652F, -0.292F, 19U, NFusionLibCommon::ESensorId::eBahrsFilter3, true }
  };

  for (unsigned uEpoch = 0U; uEpoch < kuNumberOfEpochs; ++uEpoch)
  {
    NAttitudeMonitorApi::CRedundantInputData oInput;

    oInput.Set(koAttitudeInput_1[uEpoch]);
    oInput.Set(koAttitudeInput_2[uEpoch]);
    oInput.Set(koAttitudeInput_3[uEpoch]);

    NAttitudeMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : skoSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, EDetectionResult::eGood);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, koAttitudeInput_1[uEpoch].eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, koAttitudeInput_1[uEpoch].uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, CAttitudeMonitorPolicy::GetScalarSignalByLabel(koAttitudeInput_1[uEpoch], eLabel));
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
    }
  }
}

/// ## Test design
///
/// We feed the sensor monitor with a stream of 3 matching redundant measurements. Failures are simulated for every attitude signal
/// sequentially. After an epoch with a failure there is a relaxation phase, in which the monitor receives matching measurements
/// again so that filtered decision variables converge back to normal. We create failure scenarios for all attitude signals and
/// all redundant sensors. Simulated failures shall be not less than 3x standard deviation of the worst attitude noise for
/// the given signal.
///
/// ### Expected output
///
/// The monitor shall successfully detect the simulated failures and correctly determine the faulty sensor. The monitor
/// shall provide attitude data from the non-faulty sensor with the highest priority. For the fault-free signals the monitor
/// shall perform as in the error-free case.
///
TEST_F(CAttitudeMonitorTest, RedundancyMonitorThreeValidInputsOneFailure)
{
  constexpr unsigned kuNumberOfDifferentInputs = 3U;

  const std::array<NFusionLibCommon::SAttitudeOutputData, kuNumberOfDifferentInputs> koAttitudeInputs{
      NFusionLibCommon::SAttitudeOutputData{ -0.35F, 0.56F, 33000U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SAttitudeOutputData{ 1.73F, -0.8F, 1021U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SAttitudeOutputData{ -1.88F, -1.05F, 192U, NFusionLibCommon::ESensorId::eUnknown, true }
  };

  NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::TLabeledArray<float> oSignalFaults{ 0.12F, -0.12F };

  std::array<NFusionLibCommon::ESensorId, 3> oFailedSensorIds{
    NFusionLibCommon::ESensorId::eBahrsFilter1,
    NFusionLibCommon::ESensorId::eBahrsFilter2,
    NFusionLibCommon::ESensorId::eBahrsFilter3
  };

  using ERedundantSensorLabels = NAttitudeMonitorApi::CRedundantInputData::ERedundantSensorLabels;

  for (unsigned uInputIndex = 0U; uInputIndex < kuNumberOfDifferentInputs; ++uInputIndex)
  {
    for (NFusionLibCommon::ESensorId eFailedSensor : oFailedSensorIds)
    {
      // Prepare matching inputs
      NAttitudeMonitorApi::CRedundantInputData oMatchingInput;

      auto oAttitudeData1 = koAttitudeInputs[uInputIndex];
      oAttitudeData1.eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter1;

      auto oAttitudeData2 = koAttitudeInputs[uInputIndex];
      oAttitudeData2.eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter2;

      auto oAttitudeData3 = koAttitudeInputs[uInputIndex];
      oAttitudeData3.eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter3;

      oMatchingInput.Set(oAttitudeData1);
      oMatchingInput.Set(oAttitudeData2);
      oMatchingInput.Set(oAttitudeData3);

      for (auto eFaultySignal : skoSignalLabels_)
      {
        // Simulate a failure of the desired sensor and signal
        auto oFailedAttitudeData = oMatchingInput.Get(eFailedSensor);
        SetAttitudeSignalByLabel(CAttitudeMonitorPolicy::GetScalarSignalByLabel(oFailedAttitudeData, eFaultySignal) + oSignalFaults[eFaultySignal], eFaultySignal, oFailedAttitudeData);

        auto oFaultyInput = oMatchingInput;

        oFaultyInput.Set(oFailedAttitudeData);

        // Run the monitor and evaluate results
        NAttitudeMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oFaultyInput);

        for (auto eSignalToCheck : skoSignalLabels_)
        {
          EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

          if (eSignalToCheck == eFaultySignal)
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eFailure);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, eFailedSensor);

            ERedundantSensorLabels eExpectedSensorId{ ERedundantSensorLabels::eSensor1 };

            if (NAttitudeMonitorApi::CRedundantInputData::IndexOf(eFailedSensor) == ERedundantSensorLabels::eSensor1)
            {
              // We expect data from the secondary sensor when the primary sensor fails
              eExpectedSensorId = ERedundantSensorLabels::eSensor2;
            }

            auto oExpectedAttitudeData = oMatchingInput.Get(eExpectedSensorId);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedAttitudeData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedAttitudeData.uTimestampUs_);
            EXPECT_FLOAT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CAttitudeMonitorPolicy::GetScalarSignalByLabel(oExpectedAttitudeData, eSignalToCheck));
          }
          else
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eInvalid);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);

            // We expect primary sensor
            auto oExpectedAttitudeData = oMatchingInput.Get(ERedundantSensorLabels::eSensor1);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedAttitudeData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedAttitudeData.uTimestampUs_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CAttitudeMonitorPolicy::GetScalarSignalByLabel(oExpectedAttitudeData, eSignalToCheck));
          }
        }
      }
    }
  }
}

/// ## Test design
///
/// We feed the sensor monitor with a stream of 3 matching redundant measurements. Simultaneous failures in 2 sensors
/// are simulated sequentially. After an epoch with failures there is a relaxation phase, in which the monitor receives matching
/// measurements again so that filtered decision variables converge back to normal. We create failure scenarios for all attitude signals and
/// all combinations of two simultaneous sensor failures. Simulated failures shall be not less than 3x standard deviation
/// of the worst attitude noise for the given signal.
///
/// ### Expected output
///
/// The monitor shall successfully detect the failures and fail to determine the faulty sensor. For the faulty signals,
/// the monitor shall provide an average of three redundant inputs. For the fault-free signals the monitor
/// shall perform as in the error-free case.
TEST_F(CAttitudeMonitorTest, RedundancyMonitorThreeValidInputsTwoFailures)
{
  constexpr unsigned kuNumberOfDifferentInputs = 3U;

  const std::array<NFusionLibCommon::SAttitudeOutputData, kuNumberOfDifferentInputs> koAttitudeInputs{
      NFusionLibCommon::SAttitudeOutputData{ 0.0F, 1.0F, 55000U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SAttitudeOutputData{ 0.6F, -1.0F, 2321U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SAttitudeOutputData{ -0.1F, 0.5F, 1292U, NFusionLibCommon::ESensorId::eUnknown, true }
  };

  NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::TLabeledArray<float> oSignalFaults{ -0.12F, 0.12F };

  std::array<NFusionLibCommon::ESensorId, 3> oNotFailedSensorIds{
    NFusionLibCommon::ESensorId::eBahrsFilter1,
    NFusionLibCommon::ESensorId::eBahrsFilter2,
    NFusionLibCommon::ESensorId::eBahrsFilter3
  };

  using ERedundantAttitudeLabels = NAttitudeMonitorApi::CRedundantInputData::ERedundantSensorLabels;

  for (unsigned uInputIndex = 0U; uInputIndex < kuNumberOfDifferentInputs; ++uInputIndex)
  {
    std::array<NFusionLibCommon::SAttitudeOutputData, 3> oRedundantAttitudeDataArray;

    // Set matching signals
    for (auto& orAttitudeData : oRedundantAttitudeDataArray)
    {
      orAttitudeData = koAttitudeInputs[uInputIndex];
    }

    oRedundantAttitudeDataArray[0].eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter1;
    oRedundantAttitudeDataArray[1].eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter2;
    oRedundantAttitudeDataArray[2].eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter3;

    NAttitudeMonitorApi::CRedundantInputData oMatchingInput;

    oMatchingInput.Set(oRedundantAttitudeDataArray[0]);
    oMatchingInput.Set(oRedundantAttitudeDataArray[1]);
    oMatchingInput.Set(oRedundantAttitudeDataArray[2]);

    for (NFusionLibCommon::ESensorId eNotFailedSensor : oNotFailedSensorIds)
    {
      for (auto eFaultySignal : skoSignalLabels_)
      {
        auto oRedundantAttitudeDataArrayWithFailures = oRedundantAttitudeDataArray;

        // Add failures
        float fSign{ 1.0F };

        for (auto& orAttitudeData : oRedundantAttitudeDataArrayWithFailures)
        {
          if (orAttitudeData.eSensorId_ != eNotFailedSensor)
          {
            SetAttitudeSignalByLabel(CAttitudeMonitorPolicy::GetScalarSignalByLabel(orAttitudeData, eFaultySignal) + fSign * oSignalFaults[eFaultySignal], eFaultySignal, orAttitudeData);
            fSign = -fSign;
          }
        }

        NAttitudeMonitorApi::CRedundantInputData oInput;

        oInput.Set(oRedundantAttitudeDataArrayWithFailures[0]);
        oInput.Set(oRedundantAttitudeDataArrayWithFailures[1]);
        oInput.Set(oRedundantAttitudeDataArrayWithFailures[2]);

        // Run the monitor and evaluate results
        NAttitudeMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

        for (auto eSignalToCheck : skoSignalLabels_)
        {
          EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

          if (eSignalToCheck == eFaultySignal)
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eFailure);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eFailed);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, (oRedundantAttitudeDataArrayWithFailures[0].uTimestampUs_ + \
              oRedundantAttitudeDataArrayWithFailures[1].uTimestampUs_ + \
              oRedundantAttitudeDataArrayWithFailures[2].uTimestampUs_) / 3);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, (CAttitudeMonitorPolicy::GetScalarSignalByLabel(oRedundantAttitudeDataArrayWithFailures[0], eSignalToCheck) + \
              CAttitudeMonitorPolicy::GetScalarSignalByLabel(oRedundantAttitudeDataArrayWithFailures[1], eSignalToCheck) + \
              CAttitudeMonitorPolicy::GetScalarSignalByLabel(oRedundantAttitudeDataArrayWithFailures[2], eSignalToCheck)) / 3.0F);
          }
          else
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eInvalid);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);

            // We expect primary sensor
            auto oExpectedAttitudeData = oMatchingInput.Get(ERedundantAttitudeLabels::eSensor1);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedAttitudeData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedAttitudeData.uTimestampUs_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CAttitudeMonitorPolicy::GetScalarSignalByLabel(oExpectedAttitudeData, eSignalToCheck));
          }
        }
      }
    }
  }
}

/// ## Test design
/// This is a test for the @ref CAttitudeMonitor::preprocessInputData() method.
///
/// ### Test case 1. No valid input.
/// 
/// #### Test input
/// -# Redundant input data with no valid attitude measurements.
/// 
/// #### Expected output
/// -# The function returns unmodified input data.
/// 
/// ### Test case 2. One valid input.
/// 
/// #### Test input
/// -# Redundant input data with one valid attitude measurement.
TEST_F(CAttitudeMonitorTest, preprocessInputDataLessThanTwoValidInputs)
{
  using CRedundantInputData = CAttitudeMonitor::RedundantInputData;
  using ERedundantSensorLabels = CAttitudeMonitor::RedundantInputData::ERedundantSensorLabels;

  // Test case 1
  {
    CRedundantInputData oInput;

    oInput.Set(NFusionLibCommon::SAttitudeOutputData{ 0.5F, 0.7F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter1, false });
    oInput.Set(NFusionLibCommon::SAttitudeOutputData{ 0.495F, 0.705F, 1001U, NFusionLibCommon::ESensorId::eBahrsFilter2, false });
    oInput.Set(NFusionLibCommon::SAttitudeOutputData{ 0.497F, 0.703F, 1002U, NFusionLibCommon::ESensorId::eBahrsFilter3, false });

    CAttitudeMonitor oMonitor;
    auto oOutput = preprocessInputData(oMonitor, oInput);

    for (uint8_t i = 0; i < CRedundantInputData::skiMaxRedundantMeasurementCount_; ++i)
    {
      auto value = oOutput.Get(static_cast<ERedundantSensorLabels>(i));
      auto expectedValue = oInput.Get(static_cast<ERedundantSensorLabels>(i));

      EXPECT_EQ(value.eSensorId_, expectedValue.eSensorId_);
      EXPECT_EQ(value.uTimestampUs_, expectedValue.uTimestampUs_);
      EXPECT_EQ(value.fRoll_, expectedValue.fRoll_);
      EXPECT_EQ(value.fPitch_, expectedValue.fPitch_);
      EXPECT_EQ(value.bValid_, expectedValue.bValid_);
    }
  }

  // Test case 2
  {
    struct CTestInput
    {
      float fRoll_;
      float fPitch_;
      uint32_t uTimestampUs_;
      NFusionLibCommon::ESensorId eSensorId_;
    };

    const std::vector<CTestInput> koTestInputs{
      { 0.5F, 0.7F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter1 },
      { 0.495F, 0.705F, 1001U, NFusionLibCommon::ESensorId::eBahrsFilter2 },
      { 0.497F, 0.703F, 1002U, NFusionLibCommon::ESensorId::eBahrsFilter3 }
    };

    CAttitudeMonitor oMonitor;

    for (const auto& oTestInput : koTestInputs)
    {
      CRedundantInputData oInput;
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ oTestInput.fRoll_, oTestInput.fPitch_, oTestInput.uTimestampUs_, oTestInput.eSensorId_, true });

      auto oOutput = preprocessInputData(oMonitor, oInput);

      for (uint8_t i = 0; i < CRedundantInputData::skiMaxRedundantMeasurementCount_; ++i)
      {
        auto value = oOutput.Get(static_cast<ERedundantSensorLabels>(i));
        auto expectedValue = oInput.Get(static_cast<ERedundantSensorLabels>(i));
        EXPECT_EQ(value.eSensorId_, expectedValue.eSensorId_);
        EXPECT_EQ(value.uTimestampUs_, expectedValue.uTimestampUs_);
        EXPECT_EQ(value.fRoll_, expectedValue.fRoll_);
        EXPECT_EQ(value.fPitch_, expectedValue.fPitch_);
        EXPECT_EQ(value.bValid_, expectedValue.bValid_);
      }
    }
  }
}

/// ## Test design
/// This is a test for the @ref CAttitudeMonitor::preprocessInputData() method.
/// 
/// ### Test case 1. No roll angle roll over, no pitch singularity.
/// 
/// #### Test inputs
/// -# Timestamps are arbitrary
/// -# Measurement pairs (roll, pitch)
///     - (pi/3, pi/4), (-pi/3, -pi/6)
///     - (pi - 0.05, 0.0), (pi - 0.01, 0.0)
///     - (-pi/4, 0.0), (pi/4, pi/2-0.06)
///     - (-pi/2 + 0.01, -pi/2 + 0.1), (-0.1, pi/6)
///     - (pi/3, @ref CAttitudeMonitor::skfPitchThreshold_ - 0.005), (-pi/3, -0.1)
///     - (3 * pi/4, -pi/3), (3 * pi/4, -@ref CAttitudeMonitor::skfPitchThreshold_ + 0.02)
/// 
/// All combinations of two redundant attitude data sources shall be tested.
/// 
/// #### Expected output
/// -# The function returns unmodified input data.
///
/// ### Test case 2. Roll angle roll-over, no pitch singularity.
/// 
/// #### Test inputs
/// -# Timestamps are arbitrary
/// -# Measurement pairs (roll, pitch)
///    - (pi - 0.1, pi/4), (-pi + 0.01, -pi/6)
///    - (-pi + 0.02, -pi/3), (pi - 0.04, -pi/6)
/// 
/// All combinations of two redundant attitude data sources shall be tested.
/// 
/// #### Expected output
/// -# Roll angle of the second redundant measurement equals to
///    - pi + 0.01
///    - -pi - 0.04
/// -# Rest of the data is unchanged.
/// 
/// #### Test case 3. No roll angle roll-over, pitch singularity.
/// 
/// #### Test inputs
/// -# Timestamps are arbitrary and do not affect the test logic.
/// -# Measurement pairs (roll, pitch)
///   - (pi/3, pi/2 - 0.1), (-pi/3, pi/2 - 0.01)
///   - (2 * pi/3, -pi/2 + 0.02), (4 * pi/6, -pi/2 + 0.07)
///   - (-3 * pi/4, @ref CAttitudeMonitor::skfPitchThreshold_ + 0.005),
///     (-3 * pi/4 + 0.05, @ref CAttitudeMonitor::skfPitchThreshold_ + 0.01)
///   - (-pi/6 + 0.01, -@ref CAttitudeMonitor::skfPitchThreshold_ - 0.004),
///     (-pi/6, -@ref CAttitudeMonitor::skfPitchThreshold_ - 0.002)
///   - (pi/6, @ref CAttitudeMonitor::skfPitchThreshold_ + 0.1),
///     (-pi/6, -@ref CAttitudeMonitor::skfPitchThreshold_ - 0.2)
///   - (1.0, -@ref CAttitudeMonitor::skfPitchThreshold_ - 0.15),
///     (1.05, @ref CAttitudeMonitor::skfPitchThreshold_ + 0.15)
/// 
/// All combinations of two redundant attitude data sources shall be tested.
/// 
/// #### Expected output
/// -# Timestamps, validity flags, and sensor IDs are unchanged.
/// -# The output roll and pitch angles shall match the values produced by
///    applying @ref NNavigationUtilities::EulerAnglesToEulerAngles312() with zero yaw angle value to the original
///    input values within the limits of floating-point precision.
///
/// ### Test case 4. Pitch singularity and roll over of pitch after conversion to Euler 3-1-2.
/// 
/// #### Test inputs
/// -# Timestamps are arbitrary and do not affect the test logic.
/// -# Measurement pairs (roll, pitch)
///   - (pi/2 + 0.1, pi/2 - 0.01), (-pi + 0.1, -pi/2 + 0.01)
///   - (pi - 0.05, pi/2 - 0.01), (-pi/2 + 0.1, -pi/2 + 0.01)
///   - (2 * pi/3, -pi/2 + 0.1), (-2 * pi/3, pi/2 - 0.1)
///   - (pi/2 + 0.2, -pi/2 + 0.25), (-pi/2 - 0.35, pi/2 - 0.25)
/// 
/// #### Expected output
/// -# Timestamps, validity flags, and sensor IDs are unchanged.
/// -# The output roll matches the values produced by applying @ref NNavigationUtilities::EulerAnglesToEulerAngles312()
///    with zero yaw angle value to the original input values within the limits of floating-point precision.
/// -# The output pitch angle of the first valid redundant measurement matches the value produced by
///    applying @ref NNavigationUtilities::EulerAnglesToEulerAngles312() with zero yaw angle value to the original input
///    values within the limits of floating-point precision.
/// -# The output pitch angle of the second valid redundant measurement matches the pitch angle of the first valid redundant
///    measurement plus delta, where deltas are:
///    - 3.130644242,
///    - 3.132603517,
///    - -3.041342027,
///    - -3.003574022
/// 
/// All combinations of two redundant attitude data sources shall be tested.
TEST_F(CAttitudeMonitorTest, preprocessInputDataTwoValidInputs)
{
  using CRedundantInputData = CAttitudeMonitor::RedundantInputData;
  using ERedundantSensorLabels = CAttitudeMonitor::RedundantInputData::ERedundantSensorLabels;

  struct CTestInput
  {
    float fRoll_;
    float fPitch_;
    uint32_t uTimestampUs_;
  };

  using CInputPair = std::pair<CTestInput, CTestInput>;
  using CConstants = NNavigationUtilities::CMathConstants;
  using ESensorId = NFusionLibCommon::ESensorId;

  using CSensorPair = std::pair<ESensorId, ESensorId>;

  const std::vector<CSensorPair> koSensorPairs{
    { ESensorId::eBahrsFilter1, ESensorId::eBahrsFilter2 },
    { ESensorId::eBahrsFilter1, ESensorId::eBahrsFilter3 },
    { ESensorId::eBahrsFilter2, ESensorId::eBahrsFilter3 }
  };

  CAttitudeMonitor oMonitor;

  // Test case 1
  {

    const std::vector<CInputPair> koTestInputs{
        {
          { CConstants::skfPi_ / 3.0F, CConstants::skfPi_ / 4.0F, 1000U },
          { -CConstants::skfPi_ / 3.0F, -CConstants::skfPi_ / 6.0F, 100U }
        },
        {
          { CConstants::skfPi_ - 0.05F, 0.0F, 12001U },
          { CConstants::skfPi_ - 0.01F, 0.0F, 100178U }
        },
        {
          { -CConstants::skfPi_ / 4.0F, 0.0F, 3000U },
          { CConstants::skfPi_ / 4.0F, CConstants::skfHalfPi_ - 0.06F, 110U }
        },
        {
          { -CConstants::skfHalfPi_ + 0.01F, -CConstants::skfHalfPi_ + 0.1F, 120099U },
          { -0.1F, CConstants::skfPi_ / 6.0F, 19600U }
        },
        {
          { CConstants::skfPi_ / 3.0F, skfPitchThreshold_ - 0.005F, 80045U },
          { -CConstants::skfPi_ / 3.0F, -0.1F, 16949U }
        },
        {
          { 3.0F * CConstants::skfPi_ / 4.0F, -CConstants::skfPi_ / 3.0F, 555U },
          { 3.0F * CConstants::skfPi_ / 4.0F, -skfPitchThreshold_ + 0.02F, 778899U }
        }
    };

    for (const auto& oTestInput : koTestInputs)
    {
      for (const auto& oSensorPair : koSensorPairs)
      {
        CRedundantInputData oInput;
        oInput.Set(NFusionLibCommon::SAttitudeOutputData{ oTestInput.first.fRoll_, oTestInput.first.fPitch_, oTestInput.first.uTimestampUs_, oSensorPair.first, true });
        oInput.Set(NFusionLibCommon::SAttitudeOutputData{ oTestInput.second.fRoll_, oTestInput.second.fPitch_, oTestInput.second.uTimestampUs_, oSensorPair.second, true });

        const auto oOutput = preprocessInputData(oMonitor, oInput);

        for (uint8_t i = 0; i < CRedundantInputData::skiMaxRedundantMeasurementCount_; ++i)
        {
          const auto value = oOutput.Get(static_cast<ERedundantSensorLabels>(i));
          const auto expectedValue = oInput.Get(static_cast<ERedundantSensorLabels>(i));
          EXPECT_EQ(value.eSensorId_, expectedValue.eSensorId_);
          EXPECT_EQ(value.uTimestampUs_, expectedValue.uTimestampUs_);
          EXPECT_EQ(value.fRoll_, expectedValue.fRoll_);
          EXPECT_EQ(value.fPitch_, expectedValue.fPitch_);
          EXPECT_EQ(value.bValid_, expectedValue.bValid_);
        }
      }
    }
  }

  // Test case 2
  {
    const std::vector<CInputPair> koTestInputs{
        {
          { CConstants::skfPi_ - 0.1F, CConstants::skfPi_ / 4.0F, 4000U },
          { -CConstants::skfPi_ + 0.01F, -CConstants::skfPi_ / 6.0F, 400U }
        },
        {
          { -CConstants::skfPi_ + 0.02F, -CConstants::skfPi_ / 3.0F, 52001U },
          { CConstants::skfPi_ - 0.04F, -CConstants::skfPi_ / 6.0F, 100908U }
        }
    };

    const std::vector<float> koExpectedRollAngles{
      CConstants::skfPi_ + 0.01F,
      -CConstants::skfPi_ - 0.04F
    };

    assert(koExpectedRollAngles.size() == koTestInputs.size());

    for (size_t iTestInput = 0; iTestInput < koTestInputs.size(); ++iTestInput)
    {
      const auto& oTestInput = koTestInputs[iTestInput];

      for (const auto& oSensorPair : koSensorPairs)
      {
        CRedundantInputData oInput;
        oInput.Set(NFusionLibCommon::SAttitudeOutputData{ oTestInput.first.fRoll_, oTestInput.first.fPitch_, oTestInput.first.uTimestampUs_, oSensorPair.first, true });
        oInput.Set(NFusionLibCommon::SAttitudeOutputData{ oTestInput.second.fRoll_, oTestInput.second.fPitch_, oTestInput.second.uTimestampUs_, oSensorPair.second, true });
        
        const auto oOutput = preprocessInputData(oMonitor, oInput);
        
        for (uint8_t iMeasurement = 0; iMeasurement < CRedundantInputData::skiMaxRedundantMeasurementCount_; ++iMeasurement)
        {
          const auto value = oOutput.Get(static_cast<ERedundantSensorLabels>(iMeasurement));
          const auto initialValue = oInput.Get(static_cast<ERedundantSensorLabels>(iMeasurement));

          EXPECT_EQ(value.eSensorId_, initialValue.eSensorId_);
          EXPECT_EQ(value.uTimestampUs_, initialValue.uTimestampUs_);

          if (initialValue.eSensorId_ == oSensorPair.second)
          {
            EXPECT_FLOAT_EQ(value.fRoll_, koExpectedRollAngles[iTestInput]);
          }
          else
          {
            EXPECT_FLOAT_EQ(value.fRoll_, initialValue.fRoll_);
          }

          EXPECT_EQ(value.fPitch_, initialValue.fPitch_);
          EXPECT_EQ(value.bValid_, initialValue.bValid_);
        }
      }
    }
  }

  // Test case 3
  {
    const std::vector<CInputPair> koTestInputs{
        {
          { CConstants::skfPi_ / 3.0F, CConstants::skfHalfPi_ - 0.1F, 8022U },
          { -CConstants::skfPi_ / 3.0F, CConstants::skfHalfPi_ - 0.01F, 9800U }
        },
        {
          { CConstants::skfTwoPi_ / 3.0F, -CConstants::skfHalfPi_ + 0.02F, 45009U },
          { CConstants::skfPi_ * 4.0F / 6.0F, -CConstants::skfHalfPi_ + 0.07F, 500168U }
        },
        {
          { -3.0F * CConstants::skfPi_ / 4.0F, skfPitchThreshold_ + 0.005F, 200092U },
          { -3.0F * CConstants::skfPi_ / 4.0F + 0.05F, skfPitchThreshold_ + 0.01F, 20U }
        },
        {
          { -CConstants::skfPi_ / 6.0F + 0.01F, -skfPitchThreshold_ - 0.004F, 560096U },
          { -CConstants::skfPi_ / 6.0F, -skfPitchThreshold_ - 0.002F, 49600U }
        },
        {
          { CConstants::skfPi_ / 6.0F, skfPitchThreshold_ + 0.1F, 90040U },
          { -CConstants::skfPi_ / 6.0F, -skfPitchThreshold_ - 0.2F, 76943U }
        },
        {
          { 1.0F, -skfPitchThreshold_ - 0.15F, 986U },
          { 1.05F, skfPitchThreshold_ + 0.15F, 878800U }
        }
    };

    for (const auto& oTestInput : koTestInputs)
    {
      for (const auto& oSensorPair : koSensorPairs)
      {
        CRedundantInputData oInput;
        oInput.Set(NFusionLibCommon::SAttitudeOutputData{ oTestInput.first.fRoll_, oTestInput.first.fPitch_, oTestInput.first.uTimestampUs_, oSensorPair.first, true });
        oInput.Set(NFusionLibCommon::SAttitudeOutputData{ oTestInput.second.fRoll_, oTestInput.second.fPitch_, oTestInput.second.uTimestampUs_, oSensorPair.second, true });

        const auto oOutput = preprocessInputData(oMonitor, oInput);

        for (uint8_t i = 0; i < CRedundantInputData::skiMaxRedundantMeasurementCount_; ++i)
        {
          const auto value = oOutput.Get(static_cast<ERedundantSensorLabels>(i));
          const auto initialValue = oInput.Get(static_cast<ERedundantSensorLabels>(i));

          EXPECT_EQ(value.eSensorId_, initialValue.eSensorId_);
          EXPECT_EQ(value.uTimestampUs_, initialValue.uTimestampUs_);
          EXPECT_EQ(value.bValid_, initialValue.bValid_);

          if (value.bValid_)
          {
            const NNavigationUtilities::SEulerAngles oEulerAngles{ initialValue.fRoll_, initialValue.fPitch_, 0.0F };
            const auto oEulerAngles312 = NNavigationUtilities::EulerAnglesToEulerAngles312(oEulerAngles);

            EXPECT_FLOAT_EQ(value.fRoll_, oEulerAngles312.fRoll_);
            EXPECT_FLOAT_EQ(value.fPitch_, oEulerAngles312.fPitch_);
          }
          else
          {
            EXPECT_EQ(value.fRoll_, initialValue.fRoll_);
            EXPECT_EQ(value.fPitch_, initialValue.fPitch_);
          }
        }
      }
    }
  }

  // Test case 4
  {
    const std::vector<CInputPair> koTestInputs{
        {
          { CConstants::skfHalfPi_ + 0.1F, CConstants::skfHalfPi_ - 0.01F, 76000U },
          { -CConstants::skfPi_ + 0.1F, -CConstants::skfHalfPi_ + 0.01F, 55500U }
        },
        {
          { CConstants::skfPi_ - 0.05F, CConstants::skfHalfPi_ - 0.01F, 2001U },
          { -CConstants::skfHalfPi_ + 0.1F, -CConstants::skfHalfPi_ + 0.01F, 570178U }
        },
        {
          { CConstants::skfTwoPi_ / 3.0F, -CConstants::skfHalfPi_ + 0.1F, 335009U },
          { -CConstants::skfTwoPi_ / 3.0F, CConstants::skfHalfPi_ - 0.1F, 200168U }
        },
        {
          { CConstants::skfHalfPi_ + 0.2F, -CConstants::skfHalfPi_ + 0.25F, 8600021U },
          { -CConstants::skfHalfPi_ - 0.35F, CConstants::skfHalfPi_ - 0.25F, 8900010U }
        }
    };

    const std::vector<float> koExpectedPitchDeltas{
      3.130644242F,
      3.132603517F,
      -3.041342027F,
      -3.003574022F
    };

    assert(koExpectedPitchDeltas.size() == koTestInputs.size());

    for (size_t iTestInput = 0; iTestInput < koTestInputs.size(); ++iTestInput)
    {
      const auto& oTestInput = koTestInputs[iTestInput];

      for (const auto& oSensorPair : koSensorPairs)
      {
        CRedundantInputData oInput;
        oInput.Set(NFusionLibCommon::SAttitudeOutputData{ oTestInput.first.fRoll_, oTestInput.first.fPitch_, oTestInput.first.uTimestampUs_, oSensorPair.first, true });
        oInput.Set(NFusionLibCommon::SAttitudeOutputData{ oTestInput.second.fRoll_, oTestInput.second.fPitch_, oTestInput.second.uTimestampUs_, oSensorPair.second, true });

        const auto oOutput = preprocessInputData(oMonitor, oInput);

        for (uint8_t i = 0; i < CRedundantInputData::skiMaxRedundantMeasurementCount_; ++i)
        {
          const auto value = oOutput.Get(static_cast<ERedundantSensorLabels>(i));
          const auto initialValue = oInput.Get(static_cast<ERedundantSensorLabels>(i));

          EXPECT_EQ(value.eSensorId_, initialValue.eSensorId_);
          EXPECT_EQ(value.uTimestampUs_, initialValue.uTimestampUs_);
          EXPECT_EQ(value.bValid_, initialValue.bValid_);

          if (value.bValid_)
          {
            const NNavigationUtilities::SEulerAngles oEulerAngles{ initialValue.fRoll_, initialValue.fPitch_, 0.0F };
            const auto oEulerAngles312 = NNavigationUtilities::EulerAnglesToEulerAngles312(oEulerAngles);

            EXPECT_FLOAT_EQ(value.fRoll_, oEulerAngles312.fRoll_);

            if (initialValue.eSensorId_ == oSensorPair.first)
            {
              EXPECT_FLOAT_EQ(value.fPitch_, oEulerAngles312.fPitch_);
            }
            else
            {
              EXPECT_FLOAT_EQ(value.fPitch_, oOutput.Get(oSensorPair.first).fPitch_ + koExpectedPitchDeltas[iTestInput]);
            }
          }
          else
          {
            EXPECT_EQ(value.fRoll_, initialValue.fRoll_);
            EXPECT_EQ(value.fPitch_, initialValue.fPitch_);
          }
        }
      }
    }
  }
}

/// ## Test design
/// This is a test for the @ref CAttitudeMonitor::preprocessInputData() method.
/// 
/// ### Test case 1. No roll angle roll-over, no pitch singularity.
/// 
/// #### Test inputs
/// -# Timestamps are arbitrary
/// -# Measurement triplets (roll, pitch):
///   - (pi/3, pi/4), (-pi/3, -pi/6), (pi/2, 0.0)
///   - (2 * pi/3, 0.0), (-pi/4, p/6), (-pi/6, -pi/3)
///   - (pi/2, 0.0), (-pi/2 + 0.05, pi/6), (-pi/2 + 0.015, @ref CAttitudeMonitor::skfPitchThreshold_ - 0.002)
///   - (-3 * pi/4, -pi/4), (-0.1, -@ref CAttitudeMonitor::skfPitchThreshold_ + 0.003), (-2 * pi/3, @ref CAttitudeMonitor::skfPitchThreshold_ - 0.02)
///   - (pi/3, @ref CAttitudeMonitor::skfPitchThreshold_ - 0.001), (2 * pi/3, -0.1), (3 * pi/4, 0.0)
/// 
/// #### Expected output
/// -# The function returns unmodified input data.
/// 
/// ### Test case 2. Roll angle roll-over, no pitch singularity.
/// 
/// #### Test inputs
/// -# Timestamps are arbitrary
/// -# Measurement triplets (roll, pitch):
///   - (pi - 0.1, pi/4), (-pi + 0.01, -pi/6), (pi/2, 0.0)
///   - (-pi + 0.02, -pi/3), (pi - 0.04, -pi/6), (pi - 0.05, pi/2)
///   - (-pi/2 - 0.01, 0.0F), (0.0, pi/6), (pi/2 + 0.05, -pi/4)
/// 
/// #### Expected output
/// -# Roll angle of the second and the third redundant measurementa are equal to
///    - pi + 0.01; pi/2
///    - -pi - 0.04; -pi - 0.05
///    - 0.0; -3 * pi/2 + 0.05
/// -# Rest of the data is unchanged.
/// 
/// ### Test case 3. No roll-over, pitch singularity.
/// 
/// #### Test inputs
/// -# Timestamps are arbitrary and do not affect the test logic.
/// -# Measurement triplets (roll, pitch):
///   - (pi/3, pi/2 - 0.1), (-pi/3, pi/2 - 0.01), (pi/2, pi/2 - 0.03)
///   - (2 * pi/3, -pi/2 + 0.02), (4 * pi/6, -pi/2 + 0.07), (-pi/2 + 0.1, -pi/2 + 0.01)
///   - (-3 * pi/4, @ref CAttitudeMonitor::skfPitchThreshold_ + 0.005),
///     (-3 * pi/4 + 0.05, @ref CAttitudeMonitor::skfPitchThreshold_ + 0.01),
///     (-pi/2, @ref CAttitudeMonitor::skfPitchThreshold_ + 0.015)
///   - (pi/6 + 0.01, -@ref CAttitudeMonitor::skfPitchThreshold_ - 0.004),
///     (pi/6, -@ref CAttitudeMonitor::skfPitchThreshold_ - 0.002),
///     (0.0, -@ref CAttitudeMonitor::skfPitchThreshold_ - 0.01)
///   - (-pi/3, pi/2 - 0.025), (pi/6, -pi/2 + 0.035), (pi/12, -pi/2 + 0.004)
/// 
/// #### Expected output
/// -# Timestamps, validity flags, and sensor IDs are unchanged.
/// -# The output roll and pitch angles shall match the values produced by
///    applying @ref NNavigationUtilities::EulerAnglesToEulerAngles312() with zero yaw angle value to the original
///    input values within the limits of floating-point precision.
///
/// ### Test case 4. Pitch singularity and roll over of pitch after conversion to Euler 3-1-2.
/// 
/// #### Test inputs
/// -# Timestamps are arbitrary and do not affect the test logic.
/// -# Measurement triplets (roll, pitch):
///   - (pi/2 + 0.1, pi/2 - 0.01), (-pi + 0.1, -pi/2 + 0.01), (pi/2, pi/2 - 0.03)
///   - (-pi/2, pi/2 - 0.01), (-pi/2 + 0.1, -pi/2 + 0.01), (pi/2 + 0.5, -pi/2 + 0.02)
///   - (pi/3 + 0.05, pi/2 - 0.015), (-2 * pi/3 - 0.1, -pi/2 + 0.02), (-2 * pi/3 - 0.07, -pi/2 + 0.04)
///   - (-pi/4 - 0.07, -pi/2 + 0.15), (3 * pi/4, pi/2 - 0.15), (3 * pi/4 + 0.05, pi/2 - 0.2)
/// 
/// #### Expected output
/// -# Timestamps, validity flags, and sensor IDs are unchanged.
/// -# The output roll matches the values produced by applying @ref NNavigationUtilities::EulerAnglesToEulerAngles312()
///    with zero yaw angle value to the original input values within the limits of floating-point precision.
/// -# The output pitch angle of the second and the third valid redundant measurement matche the pitch angle of the
///    first valid redundant measurement plus delta, where deltas are:
///    - 3.130644; -0.000998
///    - -3.140594; 3.132003
///    - 3.136754; 3.126052
///    - -3.133937; -3.091197
/// 
TEST_F(CAttitudeMonitorTest, preprocessInputDataThreeValidInputs)
{
  using CRedundantInputData = CAttitudeMonitor::RedundantInputData;
  using ERedundantSensorLabels = CAttitudeMonitor::RedundantInputData::ERedundantSensorLabels;
  using CConstants = NNavigationUtilities::CMathConstants;
  using ESensorId = NFusionLibCommon::ESensorId;

  struct CTestInput
  {
    float fRoll_;
    float fPitch_;
    uint32_t uTimestampUs_;
  };

  using CInputTriplet = std::tuple<CTestInput, CTestInput, CTestInput>;

  // Test case 1
  {
    const std::vector<CInputTriplet> koTestInputs{
        {
          { CConstants::skfPi_ / 3.0F, CConstants::skfPi_ / 4.0F, 1704U },
          { -CConstants::skfPi_ / 3.0F, -CConstants::skfPi_ / 6.0F, 7000236U },
          { CConstants::skfHalfPi_, 0.0F, 10000U }
        },
        {
          { CConstants::skfTwoPi_ / 3.0F, 0.0F, 12001U },
          { -CConstants::skfPi_ / 4.0F, CConstants::skfPi_ / 6.0F, 650178U },
          { -CConstants::skfPi_ / 6.0F, -CConstants::skfPi_ / 3.0F, 230U }
        },
        {
          { CConstants::skfHalfPi_, 0.0F, 3000U },
          { -CConstants::skfHalfPi_ + 0.05F, CConstants::skfPi_ / 6.0F, 210U },
          { -CConstants::skfHalfPi_ + 0.015F, skfPitchThreshold_ - 0.002F, 70000U }
        },
        {
          { -3.0F * CConstants::skfPi_ / 4.0F, -CConstants::skfPi_ / 4.0F, 720099U },
          { -0.1F, -skfPitchThreshold_ + 0.003F, 19600U },
          { -CConstants::skfTwoPi_ / 3.0F, skfPitchThreshold_ - 0.02F, 4525034U }
        },
        {
          { CConstants::skfPi_ / 3.0F, skfPitchThreshold_ - 0.001F, 80045U },
          { CConstants::skfTwoPi_ / 3.0F, -0.1F, 16949U },
          { 3.0F * CConstants::skfPi_ / 4.0F, 0.0F, 76U }
        }
    };

    CAttitudeMonitor oMonitor{};

    for (const auto& oTestInput : koTestInputs)
    {
      CRedundantInputData oInput;
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<0>(oTestInput).fRoll_, std::get<0>(oTestInput).fPitch_, std::get<0>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter1, true });
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<1>(oTestInput).fRoll_, std::get<1>(oTestInput).fPitch_, std::get<1>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter2, true });
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<2>(oTestInput).fRoll_, std::get<2>(oTestInput).fPitch_, std::get<2>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter3, true });

      const auto oOutput = preprocessInputData(oMonitor, oInput);

      for (const auto eLabel : NMonitorTypes::SRedundantSensorDataArrayTemplate::GetSensorLabels())
      {
        const auto value = oOutput.Get(eLabel);
        const auto initialValue = oInput.Get(eLabel);

        EXPECT_EQ(value.eSensorId_, initialValue.eSensorId_);
        EXPECT_EQ(value.uTimestampUs_, initialValue.uTimestampUs_);
        EXPECT_EQ(value.fRoll_, initialValue.fRoll_);
        EXPECT_EQ(value.fPitch_, initialValue.fPitch_);
        EXPECT_EQ(value.bValid_, initialValue.bValid_);
      }
    }
  }

  // Test case 2
  {
    const std::vector<CInputTriplet> koTestInputs{
        {
          { CConstants::skfPi_ - 0.1F, CConstants::skfPi_ / 4.0F, 85628U },
          { -CConstants::skfPi_ + 0.01F, -CConstants::skfPi_ / 6.0F, 35547U },
          { CConstants::skfHalfPi_, 0.0F, 50001U }
        },
        {
          { -CConstants::skfPi_ + 0.02F, -CConstants::skfPi_ / 3.0F, 802001U },
          { CConstants::skfPi_ - 0.04F, -CConstants::skfPi_ / 6.0F, 500908U },
          { CConstants::skfPi_ - 0.05F, CConstants::skfHalfPi_, 400000U }
        },
        {
          { -CConstants::skfHalfPi_ - 0.01F, 0.0F, 311U },
          { 0.0F, CConstants::skfPi_ / 6.0F, 733U },
          { CConstants::skfHalfPi_ + 0.05F, -CConstants::skfPi_ / 4.0F, 567U }
        }
    };

    const std::vector<std::tuple<float, float>> koExpectedRollAngles{
      { CConstants::skfPi_ + 0.01F,
        CConstants::skfHalfPi_
      },
      {
        -CConstants::skfPi_ - 0.04F,
        -CConstants::skfPi_ - 0.05F
      },
      {
        0.0F,
        -3.0F * CConstants::skfHalfPi_ + 0.05F
      }
    };

    assert(koExpectedRollAngles.size() == koTestInputs.size());

    CAttitudeMonitor oMonitor{};

    for (size_t iTestInput = 0; iTestInput < koTestInputs.size(); ++iTestInput)
    {
      const auto& oTestInput = koTestInputs[iTestInput];

      CRedundantInputData oInput;
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<0>(oTestInput).fRoll_, std::get<0>(oTestInput).fPitch_, std::get<0>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter1, true });
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<1>(oTestInput).fRoll_, std::get<1>(oTestInput).fPitch_, std::get<1>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter2, true });
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<2>(oTestInput).fRoll_, std::get<2>(oTestInput).fPitch_, std::get<2>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter3, true });

      const auto oOutput = preprocessInputData(oMonitor, oInput);

      for (const auto eLabel : NMonitorTypes::SRedundantSensorDataArrayTemplate::GetSensorLabels())
      {
        const auto value = oOutput.Get(eLabel);
        const auto initialValue = oInput.Get(eLabel);
        EXPECT_EQ(value.eSensorId_, initialValue.eSensorId_);
        EXPECT_EQ(value.uTimestampUs_, initialValue.uTimestampUs_);

        if (ESensorId::eBahrsFilter2 == initialValue.eSensorId_)
        {
          EXPECT_FLOAT_EQ(value.fRoll_, std::get<0>(koExpectedRollAngles[iTestInput]));
        }
        else if (ESensorId::eBahrsFilter3 == initialValue.eSensorId_)
        {
          EXPECT_FLOAT_EQ(value.fRoll_, std::get<1>(koExpectedRollAngles[iTestInput]));
        }
        else
        {
          EXPECT_FLOAT_EQ(value.fRoll_, initialValue.fRoll_);
        }

        EXPECT_EQ(value.fPitch_, initialValue.fPitch_);
        EXPECT_EQ(value.bValid_, initialValue.bValid_);
      }
    }
  }

  // Test case 3
  {
    const std::vector<CInputTriplet> koTestInputs{
        {
          { CConstants::skfPi_ / 3.0F, CConstants::skfHalfPi_ - 0.1F, 90000U },
          { -CConstants::skfPi_ / 3.0F, CConstants::skfHalfPi_ - 0.01F, 63800U },
          { CConstants::skfHalfPi_, CConstants::skfHalfPi_ - 0.03F, 8900U }
        },
        {
          { CConstants::skfTwoPi_ / 3.0F, -CConstants::skfHalfPi_ + 0.02F, 5610129U },
          { CConstants::skfPi_ * 4.0F / 6.0F, -CConstants::skfHalfPi_ + 0.07F, 2368U },
          { -CConstants::skfHalfPi_ + 0.1F, -CConstants::skfHalfPi_ + 0.01F, 2422U }
        },
        {
          { -3.0F * CConstants::skfPi_ / 4.0F, skfPitchThreshold_ + 0.005F, 63092U },
          { -3.0F * CConstants::skfPi_ / 4.0F + 0.05F, skfPitchThreshold_ + 0.01F, 63674U },
          { -CConstants::skfHalfPi_, skfPitchThreshold_ + 0.015F, 7004000U }
        },
        {
          { CConstants::skfPi_ / 6.0F + 0.01F, -skfPitchThreshold_ - 0.004F, 7840096U },
          { CConstants::skfPi_ / 6.0F, -skfPitchThreshold_ - 0.002F, 330200U },
          { 0.0F, -skfPitchThreshold_ - 0.01F, 90040U }
        },
        {
          { -CConstants::skfPi_ / 3.0F, CConstants::skfHalfPi_ - 0.025F, 3445U },
          { CConstants::skfPi_ / 6.0F, -CConstants::skfHalfPi_ + 0.035F, 5449U },
          { CConstants::skfPi_ / 12.0F, -CConstants::skfHalfPi_ + 0.004F, 454545U }
        }
    };

    CAttitudeMonitor oMonitor{};

    for (const auto& oTestInput : koTestInputs)
    {
      CRedundantInputData oInput;
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<0>(oTestInput).fRoll_, std::get<0>(oTestInput).fPitch_, std::get<0>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter1, true });
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<1>(oTestInput).fRoll_, std::get<1>(oTestInput).fPitch_, std::get<1>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter2, true });
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<2>(oTestInput).fRoll_, std::get<2>(oTestInput).fPitch_, std::get<2>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter3, true });

      const auto oOutput = preprocessInputData(oMonitor, oInput);

      for (const auto eLabel : NMonitorTypes::SRedundantSensorDataArrayTemplate::GetSensorLabels())
      {
        const auto value = oOutput.Get(eLabel);
        const auto initialValue = oInput.Get(eLabel);

        EXPECT_EQ(value.eSensorId_, initialValue.eSensorId_);
        EXPECT_EQ(value.uTimestampUs_, initialValue.uTimestampUs_);

        const NNavigationUtilities::SEulerAngles oEulerAngles{ initialValue.fRoll_, initialValue.fPitch_, 0.0F };
        const auto oEulerAngles312 = NNavigationUtilities::EulerAnglesToEulerAngles312(oEulerAngles);

        EXPECT_FLOAT_EQ(value.fRoll_, oEulerAngles312.fRoll_);
        EXPECT_FLOAT_EQ(value.fPitch_, oEulerAngles312.fPitch_);

        EXPECT_EQ(value.bValid_, initialValue.bValid_);
      }
    }    
  }

  // Test case 4
  {
    const std::vector<CInputTriplet> koTestInputs{
        {
          { CConstants::skfHalfPi_ + 0.1F, CConstants::skfHalfPi_ - 0.01F, 76000U },
          { -CConstants::skfPi_ + 0.1F, -CConstants::skfHalfPi_ + 0.01F, 55500U },
          { CConstants::skfHalfPi_, CConstants::skfHalfPi_ - 0.03F, 8900U }
        },
        {
          { -CConstants::skfHalfPi_, CConstants::skfHalfPi_ - 0.01F, 892107U },
          { -CConstants::skfHalfPi_ + 0.1F, -CConstants::skfHalfPi_ + 0.01F, 570178U },
          { CConstants::skfHalfPi_ + 0.5F, -CConstants::skfHalfPi_ + 0.02F, 400000U }
        },
        {
          { CConstants::skfPi_ / 3.0F + 0.05F, CConstants::skfHalfPi_ - 0.015F, 200092U },
          { -CConstants::skfTwoPi_ / 3.0F - 0.1F, -CConstants::skfHalfPi_ + 0.02F, 200168U },
          { -CConstants::skfTwoPi_ / 3.0F - 0.07F, -CConstants::skfHalfPi_ + 0.04F, 200000U }
        },
        {
          { -CConstants::skfPi_ / 4.0F - 0.07F, -CConstants::skfHalfPi_ + 0.15F, 8600021U },
          { 3.0F * CConstants::skfPi_ / 4.0F, CConstants::skfHalfPi_ - 0.15F, 8900010U },
          { 3.0F * CConstants::skfPi_ / 4.0F + 0.05F, CConstants::skfHalfPi_ - 0.2F, 900000U }
        }
    };

    const std::vector<std::tuple<float, float>> koExpectedPitchDeltas{
      { 3.130644242F, -0.000998F },
      { -3.140594F, 3.132003F },
      { 3.136754F, 3.126052F },
      { -3.133937F, -3.091197F }
    };

    assert(koExpectedPitchDeltas.size() == koTestInputs.size());

    CAttitudeMonitor oMonitor{};

    for (size_t iTestInput = 0; iTestInput < koTestInputs.size(); ++iTestInput)
    {
      const auto& oTestInput = koTestInputs[iTestInput];

      CRedundantInputData oInput;
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<0>(oTestInput).fRoll_, std::get<0>(oTestInput).fPitch_, std::get<0>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter1, true });
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<1>(oTestInput).fRoll_, std::get<1>(oTestInput).fPitch_, std::get<1>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter2, true });
      oInput.Set(NFusionLibCommon::SAttitudeOutputData{ std::get<2>(oTestInput).fRoll_, std::get<2>(oTestInput).fPitch_, std::get<2>(oTestInput).uTimestampUs_, ESensorId::eBahrsFilter3, true });

      const auto oOutput = preprocessInputData(oMonitor, oInput);

      for (const auto eLabel : NMonitorTypes::SRedundantSensorDataArrayTemplate::GetSensorLabels())
      {
        const auto value = oOutput.Get(eLabel);
        const auto initialValue = oInput.Get(eLabel);

        EXPECT_EQ(value.eSensorId_, initialValue.eSensorId_);
        EXPECT_EQ(value.uTimestampUs_, initialValue.uTimestampUs_);
        EXPECT_EQ(value.bValid_, initialValue.bValid_);

        const NNavigationUtilities::SEulerAngles oEulerAngles{ initialValue.fRoll_, initialValue.fPitch_, 0.0F };
        const auto oEulerAngles312 = NNavigationUtilities::EulerAnglesToEulerAngles312(oEulerAngles);

        EXPECT_FLOAT_EQ(value.fRoll_, oEulerAngles312.fRoll_);

        if (initialValue.eSensorId_ == ESensorId::eBahrsFilter2)
        {
          EXPECT_FLOAT_EQ(value.fPitch_, oOutput.Get(ESensorId::eBahrsFilter1).fPitch_ + std::get<0>(koExpectedPitchDeltas[iTestInput]));
        }
        else if (initialValue.eSensorId_ == ESensorId::eBahrsFilter3)
        {
          EXPECT_FLOAT_EQ(value.fPitch_, oOutput.Get(ESensorId::eBahrsFilter1).fPitch_ + std::get<1>(koExpectedPitchDeltas[iTestInput]));
        }
        else
        {
          EXPECT_FLOAT_EQ(value.fPitch_, oEulerAngles312.fPitch_);
        }
      }
    }
  }
}

