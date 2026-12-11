/// @file CVerticalChannelMonitorUT.cpp
/// @brief Unit tests for the class CVerticalChannelMonitor.
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "CVerticalChannelMonitor.h"

class CVerticalChannelMonitorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    opMonitor_ = new CVerticalChannelMonitor;
  }

  void TearDown() override
  {
    if (nullptr != opMonitor_)
    {
      delete opMonitor_;
    }
  }

  using EScalarSignals = NVerticalChannelMonitorApi::COutputData::EScalarSignals;
  using EDetectionResult = NVerticalChannelMonitorApi::COutputData::EDetectionResult;
  using EIsolationResult = NVerticalChannelMonitorApi::COutputData::EIsolationResult;
  using ERedundantSensorLabels = NMonitorTypes::SRedundantSensorDataArrayTemplate::EnumType;

  void SetVerticalChannelSignalByLabel(float fValue, EScalarSignals eSignal, NFusionLibCommon::SVerticalChannelData& orMeasurement)
  {
    switch (eSignal)
    {
    case EScalarSignals::eHeight:
      orMeasurement.fHeight_ = fValue;
      break;
    case EScalarSignals::eVelocityDown:
      orMeasurement.fVelocityDown_ = fValue;
      break;
    default:
      assert(false);
      break;
    }
  }

  static constexpr std::array<EScalarSignals, 2> skoSignalLabels_{ EScalarSignals::eHeight, EScalarSignals::eVelocityDown };
  CVerticalChannelMonitor* opMonitor_{ nullptr };
};

/// @brief Verify that the monitor state getter works as expected.
TEST_F(CVerticalChannelMonitorTest, GetState)
{
  CVerticalChannelMonitor oVerticalChannelMonitor;
  EXPECT_EQ(oVerticalChannelMonitor.GetState(), NMonitorTypes::EMonitorState::eRunning);
}

/// ## Test design
///
/// The monitor is properly initialized. Then it is called with no valid input from vertical channel sensors.
///
/// ### Expected result
///
/// All output signals are marked "invalid".
TEST_F(CVerticalChannelMonitorTest, RedundancyMonitorNoValidInput)
{
  NVerticalChannelMonitorApi::CRedundantInputData oInput;
  NVerticalChannelMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

  for (auto eLabel : skoSignalLabels_)
  {
    EXPECT_FALSE(oOutput.GetSignal(eLabel).bValid_);
  }

  std::array<NFusionLibCommon::SVerticalChannelData, 3> oVerticalChannelMeasurements{
    NFusionLibCommon::SVerticalChannelData{ 101.0F, -4.5F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter1, false },
    NFusionLibCommon::SVerticalChannelData{ 12.0F, 40.4F, 1100U, NFusionLibCommon::ESensorId::eBahrsFilter2, false },
    NFusionLibCommon::SVerticalChannelData{ 1020.88F, 0.77F, 1200U, NFusionLibCommon::ESensorId::eBahrsFilter3, false } };

  oInput.Set(oVerticalChannelMeasurements[0]);
  oInput.Set(oVerticalChannelMeasurements[1]);
  oInput.Set(oVerticalChannelMeasurements[2]);

  oOutput = opMonitor_->RedundancyMonitor(oInput);

  for (auto eLabel : skoSignalLabels_)
  {
    EXPECT_FALSE(oOutput.GetSignal(eLabel).bValid_);
  }
}

/// ## Test design
///
/// The monitor is properly initialized. Then it receives only one valid input and the redundancy-based check is triggered.
///
/// ### Expected result
///
/// -# The monitor provides the received vertical channel data to the output interface.
/// -# Detection status is "unavailable" for all vertical channel signals.
/// -# Isolation status is "invalid" for all vertical channel signals.
/// -# Isolated sensor ID is "unknown" for all vertical channel signals.
TEST_F(CVerticalChannelMonitorTest, RedundancyMonitorOneValidInput)
{
  std::array<NFusionLibCommon::SVerticalChannelData, 3> oVerticalChannelMeasurements{
    NFusionLibCommon::SVerticalChannelData{ 3017.0F, 13.5F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
    NFusionLibCommon::SVerticalChannelData{ 210.89F, -3.85F, 1100U, NFusionLibCommon::ESensorId::eBahrsFilter2, true },
    NFusionLibCommon::SVerticalChannelData{ -201.22F, 7.86F, 1200U, NFusionLibCommon::ESensorId::eBahrsFilter3, true } };


  for (auto& oVerticalChannelData : oVerticalChannelMeasurements)
  {
    NVerticalChannelMonitorApi::CRedundantInputData oInput;

    oInput.Set(oVerticalChannelData);

    NVerticalChannelMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : skoSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, EDetectionResult::eUnavailable);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, oVerticalChannelData.eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, oVerticalChannelData.uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oVerticalChannelData, eLabel));
    }
  }
}

/// ## Test design
///
/// The monitor is properly initialized. Before the redundancy-based check is triggered, the monitor
/// receives a pair of matching vertical channel measurements originating from two different sensors. The test shall include all
/// possible combinations of 2 vertical channel data sets.
///
/// ### Expected result
///
/// -# The monitor provides data of the vertical channel sensor that has got higher priority, all the signals are valid.
/// -# Fault detection status is "good".
/// -# Fault isolation status is "invalid".
/// -# Isolated sensor ID is "unknown".
TEST_F(CVerticalChannelMonitorTest, RedundancyMonitorTwoValidInputsNoFailure)
{
  using CVerticalChannelDataPair = std::pair<NFusionLibCommon::SVerticalChannelData, NFusionLibCommon::SVerticalChannelData>;

  const std::array<CVerticalChannelDataPair, 3> koVerticalChannelDataPairs{
    CVerticalChannelDataPair{
      NFusionLibCommon::SVerticalChannelData{ 334.17F, 1.5F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
      NFusionLibCommon::SVerticalChannelData{ 335.2F, 1.57F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true }
    },
    CVerticalChannelDataPair{
      NFusionLibCommon::SVerticalChannelData{ 324.17F, 1.86F, 2000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
      NFusionLibCommon::SVerticalChannelData{ 321.17F, 1.82F, 2020U, NFusionLibCommon::ESensorId::eBahrsFilter3, true }
    },
    CVerticalChannelDataPair{
      NFusionLibCommon::SVerticalChannelData{ 315.9F, 2.4F, 3000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true },
      NFusionLibCommon::SVerticalChannelData{ 317.23F, 2.48F, 3030U, NFusionLibCommon::ESensorId::eBahrsFilter3, true }
    }
  };

  for (const auto& oPair : koVerticalChannelDataPairs)
  {
    NVerticalChannelMonitorApi::CRedundantInputData oInput;
    oInput.Set(oPair.first);
    oInput.Set(oPair.second);

    NVerticalChannelMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : skoSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, EDetectionResult::eGood);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, oPair.first.eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, oPair.first.uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oPair.first, eLabel));
    }
  }
}

/// ## Test design
///
/// The monitor is properly initialized. Before the redundancy-based check is triggered, the monitor
/// receives a pair of non-matching vertical channel measurements that are marked valid and originate from two different sources.
/// After initialization, the monitor shall receive inputs with 2 valid vertical channel measurements for 2 seconds, so that
/// the low-pass filtered decision variable stabilizes. Failures are simulated on all vertical channel signals sequentially.
/// More than 1 vertical channel measurement value set is checked. Different vertical channel signal source pairs need to be used as input.
///
/// ### Expected results
///
/// -# Error-free vertical channel signals are provided, marked valid, with detection status "good", isolation status "invalid".
/// -# Error-free vertical channel signals originate from the vertical channel sensor with the higher priority.
/// -# Simulated vertical channel signal failures are detected correctly.
/// -# Detection status of the faulty signal is "failure".
/// -# Isolation status of the faulty sensor is "unavailable".
/// -# Isolated sensor ID is "unknown" for all signals.
/// -# The provided vertical channel data (for the faulty signal) is the mean value of the two inputs.
/// -# Sensor ID of the faulty vertical channel signal is "unknown".
TEST_F(CVerticalChannelMonitorTest, RedundancyMonitorTwoValidInputsWithFailure)
{
  using CVerticalChannelDataPair = std::pair<NFusionLibCommon::SVerticalChannelData, NFusionLibCommon::SVerticalChannelData>;

  // Note that in the pairs listed below the first vertical channel source always has higher priority
  const std::array<CVerticalChannelDataPair, 3> koVerticalChannelDataPairs{
    CVerticalChannelDataPair{
      NFusionLibCommon::SVerticalChannelData{ 0.0F, 10.3F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
      NFusionLibCommon::SVerticalChannelData{ 0.01F, 10.35F, 1000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true }
    },
    CVerticalChannelDataPair{
      NFusionLibCommon::SVerticalChannelData{ 5001.2F, -3.7F, 2000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
      NFusionLibCommon::SVerticalChannelData{ 5001.0F, -3.73F, 2020U, NFusionLibCommon::ESensorId::eBahrsFilter3, true }
    },
    CVerticalChannelDataPair{
      NFusionLibCommon::SVerticalChannelData{ -50.67F, 7.73F, 3000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true },
      NFusionLibCommon::SVerticalChannelData{ -50.80F, 7.68F, 3030U, NFusionLibCommon::ESensorId::eBahrsFilter3, true }
    }
  };

  // We choose 4x standard deviation of the noisiest sensor
  NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::TLabeledArray<float> oSignalFaults{ -40.0F, 0.7F };

  for (auto& oPair : koVerticalChannelDataPairs)
  {
    for (auto eLabelOfFaultySignal : skoSignalLabels_)
    {
      NVerticalChannelMonitorApi::CRedundantInputData oInput;

      // We will add a fault to the first from the pair.
      auto oFirstVerticalChannelData = oPair.first;
      SetVerticalChannelSignalByLabel(CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oPair.first, eLabelOfFaultySignal) + oSignalFaults[eLabelOfFaultySignal], eLabelOfFaultySignal, oFirstVerticalChannelData);

      oInput.Set(oFirstVerticalChannelData);
      oInput.Set(oPair.second);

      NVerticalChannelMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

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
          EXPECT_FLOAT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, 0.5F * (CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oPair.first, eSignalToCheck) + \
            CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oPair.second, eSignalToCheck) + oSignalFaults[eLabelOfFaultySignal]));
        }
        else
        {
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eGood);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eInvalid);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oPair.first.eSensorId_);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oPair.first.uTimestampUs_);
          EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oPair.first, eSignalToCheck));
        }
      }
    }
  }
}

/// ## Test design
///
/// The monitor is initialized. After the initialization the monitor receives sets of 3 valid and matching vertical channel measurements.
/// Several vertical channel signal value sets are checked.
///
/// ### Expected results
///
/// -# The monitor provides data from the primary vertical channel sensor.
/// -# For all vertical channel signals detection status is "good".
/// -# For all vertical channel signals isolation status is "invalid".
/// -# For all vertical channel signals isolated sensor ID is "unknown".
TEST_F(CVerticalChannelMonitorTest, RedundancyMonitorThreeValidInputsNoFailure)
{
  constexpr unsigned kuNumberOfEpochs = 3U;

  const std::array<NFusionLibCommon::SVerticalChannelData, kuNumberOfEpochs> koVerticalChannelInput_1{
      NFusionLibCommon::SVerticalChannelData{ 655.1F, 9.35F, 10000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
      NFusionLibCommon::SVerticalChannelData{ -11.3F, -0.45F, 20000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true },
      NFusionLibCommon::SVerticalChannelData{ 2781.9F, 40.88F, 30000U, NFusionLibCommon::ESensorId::eBahrsFilter1, true }
  };

  const std::array<NFusionLibCommon::SVerticalChannelData, kuNumberOfEpochs> koVerticalChannelInput_2{
    NFusionLibCommon::SVerticalChannelData{ 655.35F, 9.32F, 10000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true },
    NFusionLibCommon::SVerticalChannelData{ -11.7F, -0.41F, 20000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true },
    NFusionLibCommon::SVerticalChannelData{ 2782.23F, 40.88F, 30000U, NFusionLibCommon::ESensorId::eBahrsFilter2, true }
  };

  const std::array<NFusionLibCommon::SVerticalChannelData, kuNumberOfEpochs> koVerticalChannelInput_3{
    NFusionLibCommon::SVerticalChannelData{ 655.01F, 9.27F, 10000U, NFusionLibCommon::ESensorId::eBahrsFilter3, true },
    NFusionLibCommon::SVerticalChannelData{ -11.76F, -0.42F, 20000U, NFusionLibCommon::ESensorId::eBahrsFilter3, true },
    NFusionLibCommon::SVerticalChannelData{ 2781.74F, 40.88F, 30000U, NFusionLibCommon::ESensorId::eBahrsFilter3, true }
  };

  for (unsigned uEpoch = 0U; uEpoch < kuNumberOfEpochs; ++uEpoch)
  {
    NVerticalChannelMonitorApi::CRedundantInputData oInput;

    oInput.Set(koVerticalChannelInput_1[uEpoch]);
    oInput.Set(koVerticalChannelInput_2[uEpoch]);
    oInput.Set(koVerticalChannelInput_3[uEpoch]);

    NVerticalChannelMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : skoSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, EDetectionResult::eGood);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, koVerticalChannelInput_1[uEpoch].eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, koVerticalChannelInput_1[uEpoch].uTimestampUs_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).fSignal_, CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(koVerticalChannelInput_1[uEpoch], eLabel));
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
    }
  }
}

/// ## Test design
///
/// We feed the sensor monitor with a stream of 3 matching redundant measurements. Failures are simulated for every vertical channel signal
/// sequentially. After an epoch with a failure there is a relaxation phase, in which the monitor receives matching measurements
/// again so that filtered decision variables converge back to normal. We create failure scenarios for all vertical channel signals and
/// all redundant sensors. Simulated failures shall be not less than 3x standard deviation of the worst vertical channel noise for
/// the given signal.
///
/// ### Expected output
///
/// The monitor shall successfully detect the simulated failures and correctly determines the faulty sensor. The monitor
/// shall provide vertical channel data from the non-faulty sensor with the highest priority. For the fault-free signals the monitor
/// shall perform as in the error-free case.
TEST_F(CVerticalChannelMonitorTest, RedundancyMonitorThreeValidInputsOneFailure)
{
  constexpr unsigned kuNumberOfDifferentInputs = 3U;

  const std::array<NFusionLibCommon::SVerticalChannelData, kuNumberOfDifferentInputs> koVerticalChannelInputs{
      NFusionLibCommon::SVerticalChannelData{ 11.2F, -22.3F, 33000U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SVerticalChannelData{ 5.0F, 3.45F, 23210U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SVerticalChannelData{ -50.41F, 21.79F, 12920U, NFusionLibCommon::ESensorId::eUnknown, true }
  };

  NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::TLabeledArray<float> oSignalFaults{ 40.F, -0.7F };

  std::array<NFusionLibCommon::ESensorId, 3> oFailedSensorIds{
    NFusionLibCommon::ESensorId::eBahrsFilter1,
    NFusionLibCommon::ESensorId::eBahrsFilter2,
    NFusionLibCommon::ESensorId::eBahrsFilter3
  };

  using ERedundantSensorLabels = NVerticalChannelMonitorApi::CRedundantInputData::ERedundantSensorLabels;

  for (unsigned uInputIndex = 0U; uInputIndex < kuNumberOfDifferentInputs; ++uInputIndex)
  {
    for (NFusionLibCommon::ESensorId eFailedSensor : oFailedSensorIds)
    {
      // Prepare matching inputs
      NVerticalChannelMonitorApi::CRedundantInputData oMatchingInput;

      auto oVerticalChannelData1 = koVerticalChannelInputs[uInputIndex];
      oVerticalChannelData1.eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter1;

      auto oVerticalChannelData2 = koVerticalChannelInputs[uInputIndex];
      oVerticalChannelData2.eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter2;

      auto oVerticalChannelData3 = koVerticalChannelInputs[uInputIndex];
      oVerticalChannelData3.eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter3;

      oMatchingInput.Set(oVerticalChannelData1);
      oMatchingInput.Set(oVerticalChannelData2);
      oMatchingInput.Set(oVerticalChannelData3);

      for (auto eFaultySignal : skoSignalLabels_)
      {
        // Simulate a failure of the desired sensor and signal
        auto oFailedVerticalChannelData = oMatchingInput.Get(eFailedSensor);
        SetVerticalChannelSignalByLabel(CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oFailedVerticalChannelData, eFaultySignal) + oSignalFaults[eFaultySignal], eFaultySignal, oFailedVerticalChannelData);

        auto oFaultyInput = oMatchingInput;

        oFaultyInput.Set(oFailedVerticalChannelData);

        // Run the monitor and evaluate results
        NVerticalChannelMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oFaultyInput);

        for (auto eSignalToCheck : skoSignalLabels_)
        {
          EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

          if (eSignalToCheck == eFaultySignal)
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eFailure);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, eFailedSensor);

            ERedundantSensorLabels eExpectedSensorId{ ERedundantSensorLabels::eSensor1 };

            if (NVerticalChannelMonitorApi::CRedundantInputData::IndexOf(eFailedSensor) == ERedundantSensorLabels::eSensor1)
            {
              // We expect data from the secondary vertical channel sensor when the primary sensor fails
              eExpectedSensorId = ERedundantSensorLabels::eSensor2;
            }

            auto oExpectedVerticalChannelData = oMatchingInput.Get(eExpectedSensorId);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedVerticalChannelData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedVerticalChannelData.uTimestampUs_);
            EXPECT_FLOAT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oExpectedVerticalChannelData, eSignalToCheck));
          }
          else
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eInvalid);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);

            // We expect primary vertical channel sensor
            auto oExpectedVerticalChannelData = oMatchingInput.Get(ERedundantSensorLabels::eSensor1);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedVerticalChannelData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedVerticalChannelData.uTimestampUs_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oExpectedVerticalChannelData, eSignalToCheck));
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
/// measurements again so that filtered decision variables converge back to normal. We create failure scenarios for all vertical channel signals and
/// all combinations of two simultaneous sensor failures. Simulated failures shall be not less than 3x standard deviation
/// of the worst vertical channel noise for the given signal.
///
/// ### Expected output
///
/// The monitor shall successfully detect the failures and fail to determine the faulty sensor. For the faulty signals,
/// the monitor shall provide an average of three redundant inputs. For the fault-free signals the monitor
/// shall perform as in the error-free case.
TEST_F(CVerticalChannelMonitorTest, RedundancyMonitorThreeValidInputsTwoFailures)
{
  constexpr unsigned kuNumberOfDifferentInputs = 3U;

  const std::array<NFusionLibCommon::SVerticalChannelData, kuNumberOfDifferentInputs> koVerticalChannelInputs{
      NFusionLibCommon::SVerticalChannelData{ 876.5F, 12.34F, 55000U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SVerticalChannelData{ 5678.9F, -32.1F, 23210U, NFusionLibCommon::ESensorId::eUnknown, true },
      NFusionLibCommon::SVerticalChannelData{ -426.5F, -0.44F, 12920U, NFusionLibCommon::ESensorId::eUnknown, true }
  };

  NVerticalChannelMonitorApi::SArrayLabeledByVerticalChannelSignals::TLabeledArray<float> oSignalFaults{ 50.0F, 0.65F };

  std::array<NFusionLibCommon::ESensorId, 3> oNotFailedSensorIds{
    NFusionLibCommon::ESensorId::eBahrsFilter1,
    NFusionLibCommon::ESensorId::eBahrsFilter2,
    NFusionLibCommon::ESensorId::eBahrsFilter3
  };

  using ERedundantSensorLabels = NVerticalChannelMonitorApi::CRedundantInputData::ERedundantSensorLabels;

  for (unsigned uInputIndex = 0U; uInputIndex < kuNumberOfDifferentInputs; ++uInputIndex)
  {
    std::array<NFusionLibCommon::SVerticalChannelData, 3> oRedundantVerticalChannelDataArray;

    // Set matching signals
    for (auto& orVerticalChannelData : oRedundantVerticalChannelDataArray)
    {
      orVerticalChannelData = koVerticalChannelInputs[uInputIndex];
    }

    oRedundantVerticalChannelDataArray[0].eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter1;
    oRedundantVerticalChannelDataArray[1].eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter2;
    oRedundantVerticalChannelDataArray[2].eSensorId_ = NFusionLibCommon::ESensorId::eBahrsFilter3;

    NVerticalChannelMonitorApi::CRedundantInputData oMatchingInput;

    oMatchingInput.Set(oRedundantVerticalChannelDataArray[0]);
    oMatchingInput.Set(oRedundantVerticalChannelDataArray[1]);
    oMatchingInput.Set(oRedundantVerticalChannelDataArray[2]);

    for (NFusionLibCommon::ESensorId eNotFailedSensor : oNotFailedSensorIds)
    {
      for (auto eFaultySignal : skoSignalLabels_)
      {
        auto oRedundantVerticalChannelDataArrayWithFailures = oRedundantVerticalChannelDataArray;

        // Add failures
        float fSign{ 1.0F };

        for (auto& orVerticalChannelData : oRedundantVerticalChannelDataArrayWithFailures)
        {
          if (orVerticalChannelData.eSensorId_ != eNotFailedSensor)
          {
            SetVerticalChannelSignalByLabel(CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(orVerticalChannelData, eFaultySignal) + fSign * oSignalFaults[eFaultySignal], eFaultySignal, orVerticalChannelData);
            fSign = -fSign;
          }
        }

        NVerticalChannelMonitorApi::CRedundantInputData oInput;

        oInput.Set(oRedundantVerticalChannelDataArrayWithFailures[0]);
        oInput.Set(oRedundantVerticalChannelDataArrayWithFailures[1]);
        oInput.Set(oRedundantVerticalChannelDataArrayWithFailures[2]);

        // Run the monitor and evaluate results
        NVerticalChannelMonitorApi::COutputData oOutput = opMonitor_->RedundancyMonitor(oInput);

        for (auto eSignalToCheck : skoSignalLabels_)
        {
          EXPECT_TRUE(oOutput.GetSignal(eSignalToCheck).bValid_);

          if (eSignalToCheck == eFaultySignal)
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eFailure);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eFailed);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, (oRedundantVerticalChannelDataArrayWithFailures[0].uTimestampUs_ + \
              oRedundantVerticalChannelDataArrayWithFailures[1].uTimestampUs_ + \
              oRedundantVerticalChannelDataArrayWithFailures[2].uTimestampUs_) / 3);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, (CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oRedundantVerticalChannelDataArrayWithFailures[0], eSignalToCheck) + \
              CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oRedundantVerticalChannelDataArrayWithFailures[1], eSignalToCheck) + \
              CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oRedundantVerticalChannelDataArrayWithFailures[2], eSignalToCheck)) / 3.0F);
          }
          else
          {
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eDetectionResults_, EDetectionResult::eGood);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolationResults_, EIsolationResult::eInvalid);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);

            // We expect primary vertical channel sensor
            auto oExpectedVerticalChannelData = oMatchingInput.Get(ERedundantSensorLabels::eSensor1);

            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).eSensorId_, oExpectedVerticalChannelData.eSensorId_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).uTimestampUs_, oExpectedVerticalChannelData.uTimestampUs_);
            EXPECT_EQ(oOutput.GetSignal(eSignalToCheck).fSignal_, CVerticalChannelMonitorPolicy::GetScalarSignalByLabel(oExpectedVerticalChannelData, eSignalToCheck));
          }
        }
      }
    }
  }
}
