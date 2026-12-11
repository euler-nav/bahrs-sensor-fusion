/// @file CMagneticHeadingMonitorUT.cpp
/// @brief Unit tests for the magnetic heading monitor.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

 #include "gtest/gtest.h"
 #include "CMagneticHeadingMonitor.h"
 #include "NavigationUtilities.h"
 #include "CMathConstants.h"

template<class MonitorType>
class TTestableMagneticHeadingMonitor : public MonitorType
{
public:
  using MonitorType::MonitorType;
  using MonitorType::preprocessInputData;
};

struct SMagneticHeadingMonitorTraitsBahrsV2
{
  using MonitorType = CMagneticHeadingMonitorBahrsV2;
  using PolicyType = CMagneticHeadingMonitorPolicy<EHardwareVersion::eBahrsV2>;
  static constexpr const char* kcpDebugCsv = "magnetic_heading_monitor_debug_output_bahrs_v2.csv";
};

struct SMagneticHeadingMonitorTraitsBahrsV3
{
  using MonitorType = CMagneticHeadingMonitorBahrsV3;
  using PolicyType = CMagneticHeadingMonitorPolicy<EHardwareVersion::eBahrsV3>;
  static constexpr const char* kcpDebugCsv = "magnetic_heading_monitor_debug_output_bahrs_v3.csv";
};

template <class Traits>
class CMagneticHeadingMonitorTypedTest : public ::testing::Test
{
protected:
  using CMagneticHeadingMonitorType = typename Traits::MonitorType;
  using CTestableMagneticHeadingMonitorType = TTestableMagneticHeadingMonitor<CMagneticHeadingMonitorType>;
  using CMagneticHeadingMonitorPolicyType = typename Traits::PolicyType;
  using CRedundantInputData = typename CMagneticHeadingMonitorType::RedundantInputData;
  using COutputData = typename CMagneticHeadingMonitorType::OutputData;
  using CMeasurement = typename CRedundantInputData::DataType;

  static constexpr const char* skacpDebugOutputFilename = Traits::kcpDebugCsv;

  void SetUp() override
  {
#ifdef _MSC_VER
    opMonitor_ = new CTestableMagneticHeadingMonitorType{ skacpDebugOutputFilename };
#else
    opMonitor_ = new CTestableMagneticHeadingMonitorType{};
#endif // _MSC_VER
  }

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

  static constexpr std::array<NFusionLibCommon::ESensorId, 3> skoSensorIds_{
    NFusionLibCommon::ESensorId::eMagneticHeadingFilter1,
    NFusionLibCommon::ESensorId::eMagneticHeadingFilter2,
    NFusionLibCommon::ESensorId::eMagneticHeadingFilter3 };

  void SetHeadingSignalByLabel(float fValue, EScalarSignals eSignal, CMeasurement& orMeasurement)
  {
    switch (eSignal)
    {
    case EScalarSignals::eMagneticHeading:
      orMeasurement.fMagneticHeading_ = fValue;
      break;
    default:
      assert(false);
      break;
    }
  }

  auto preprocessInputData(const CTestableMagneticHeadingMonitorType& korMonitor, const CRedundantInputData& korInput) const
  {
    return korMonitor.preprocessInputData(korInput);
  }

  static float NormalizeHeading(float fHeading)
  {
    using CMathConstants = NNavigationUtilities::CMathConstants;

    fHeading = ::fmodf(fHeading, CMathConstants::skfTwoPi_);

    if (fHeading < 0.0F)
    {
      fHeading += CMathConstants::skfTwoPi_;
    }

    return fHeading;
  }

  CTestableMagneticHeadingMonitorType* opMonitor_{ nullptr };
  const typename COutputData::SLabeledArrayStruct::CSensorLabels koSignalLabels_{ COutputData::SLabeledArrayStruct::GetSensorLabels() };
};

using MagneticHeadingMonitorTestTypes = ::testing::Types<SMagneticHeadingMonitorTraitsBahrsV2, SMagneticHeadingMonitorTraitsBahrsV3>;
TYPED_TEST_SUITE(CMagneticHeadingMonitorTypedTest, MagneticHeadingMonitorTestTypes);

/// @brief Verify that the monitor state getter works as expected.
TYPED_TEST(CMagneticHeadingMonitorTypedTest, GetState)
{
#ifdef _MSC_VER
  typename TestFixture::CTestableMagneticHeadingMonitorType oMonitor{ TestFixture::skacpDebugOutputFilename };
#else
  typename TestFixture::CTestableMagneticHeadingMonitorType oMonitor{};
#endif // _MSC_VER

  EXPECT_EQ(oMonitor.GetState(), NMonitorTypes::EMonitorState::eRunning);
}

/// ## Test design
///
/// The monitor is properly initialized. Then it is called with no valid input from magnetic heading sensors.
///
/// ### Expected result
///
/// All output signals are marked "invalid".
TYPED_TEST(CMagneticHeadingMonitorTypedTest, RedundancyMonitorNoValidInput)
{
  using CRedundantInputData = typename TestFixture::CRedundantInputData;
  using CMeasurement = typename TestFixture::CMeasurement;

  CRedundantInputData oInput;
  auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);

  for (auto eLabel : this->koSignalLabels_)
  {
    EXPECT_FALSE(oOutput.GetSignal(eLabel).bValid_);
  }

  std::array<CMeasurement, 3> oMeasurements{
    CMeasurement{ 1.0F, 1000U, TestFixture::skoSensorIds_[0], false },
    CMeasurement{ 2.0F, 1100U, TestFixture::skoSensorIds_[1], false },
    CMeasurement{ 3.0F, 1200U, TestFixture::skoSensorIds_[2], false } };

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
/// The monitor is properly initialized. Then it receives only one valid input and the redundancy-based check is triggered.
///
/// ### Expected result
///
/// -# The monitor provides the received magnetic heading data to the output interface.
/// -# Detection status is "unavailable".
/// -# Isolation status is "invalid".
/// -# Isolated sensor ID is "unknown".
TYPED_TEST(CMagneticHeadingMonitorTypedTest, RedundancyMonitorOneValidInput)
{
  using CMeasurement = typename TestFixture::CMeasurement;

  std::array<CMeasurement, 3> oMeasurements{
    CMeasurement{ 1.0F, 1000U, TestFixture::skoSensorIds_[0], true },
    CMeasurement{ 2.0F, 1100U, TestFixture::skoSensorIds_[1], true },
    CMeasurement{ 3.0F, 1200U, TestFixture::skoSensorIds_[2], true } };

  for (auto& oMeasurement : oMeasurements)
  {
    typename TestFixture::CRedundantInputData oInput;

    oInput.Set(oMeasurement);

    auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : this->koSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, TestFixture::EDetectionResult::eUnavailable);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, oMeasurement.eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, oMeasurement.uTimestampUs_);
      EXPECT_FLOAT_EQ(oOutput.GetSignal(eLabel).fSignal_, TestFixture::CMagneticHeadingMonitorPolicyType::GetScalarSignalByLabel(oMeasurement, eLabel));
    }
  }
}

/// ## Test design
///
/// The monitor is properly initialized. Before the redundancy-based check is triggered, the monitor
/// receives a pair of matching magnetic heading measurements originating from two different sensors.
///
/// ### Expected result
///
/// -# The monitor provides data of the magnetic heading source that has got higher priority.
/// -# Fault detection status is "good".
/// -# Fault isolation status is "invalid".
/// -# Isolated sensor ID is "unknown".
TYPED_TEST(CMagneticHeadingMonitorTypedTest, RedundancyMonitorTwoValidInputsNoFailure)
{
  using CMeasurement = typename TestFixture::CMeasurement;
  using CInputDataPair = std::pair<CMeasurement, CMeasurement>;

  const std::array<CInputDataPair, 3> koInputDataPairs{
    CInputDataPair{
      CMeasurement{ 1.10F, 1000U, TestFixture::skoSensorIds_[0], true },
      CMeasurement{ 1.12F, 1000U, TestFixture::skoSensorIds_[1], true } },
    CInputDataPair{
      CMeasurement{ 2.25F, 2000U, TestFixture::skoSensorIds_[0], true },
      CMeasurement{ 2.23F, 2020U, TestFixture::skoSensorIds_[2], true } },
    CInputDataPair{
      CMeasurement{ 4.40F, 3000U, TestFixture::skoSensorIds_[1], true },
      CMeasurement{ 4.43F, 3030U, TestFixture::skoSensorIds_[2], true } }
  };

  for (const auto& oPair : koInputDataPairs)
  {
    typename TestFixture::CRedundantInputData oInput;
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
      EXPECT_FLOAT_EQ(oOutput.GetSignal(eLabel).fSignal_, TestFixture::CMagneticHeadingMonitorPolicyType::GetScalarSignalByLabel(oPair.first, eLabel));
    }
  }
}

/// ## Test design
///
/// The monitor is properly initialized. Before the redundancy-based check is triggered, the monitor
/// receives a pair of non-matching magnetic heading measurements that are marked valid and originate from two different sensors.
///
/// ### Expected results
///
/// -# The simulated magnetic heading failure is detected correctly.
/// -# The fault isolation status is "unavailable".
/// -# The provided magnetic heading is the mean value of the two inputs.
/// -# Sensor ID of the provided magnetic heading is "unknown".
TYPED_TEST(CMagneticHeadingMonitorTypedTest, RedundancyMonitorTwoValidInputsWithFailure)
{
  using CMeasurement = typename TestFixture::CMeasurement;
  using CInputDataPair = std::pair<CMeasurement, CMeasurement>;

  const std::array<CInputDataPair, 3> koInputDataPairs{
    CInputDataPair{
      CMeasurement{ 1.20F, 1000U, TestFixture::skoSensorIds_[0], true },
      CMeasurement{ 1.20F, 1000U, TestFixture::skoSensorIds_[1], true } },
    CInputDataPair{
      CMeasurement{ 2.50F, 2000U, TestFixture::skoSensorIds_[0], true },
      CMeasurement{ 2.52F, 2020U, TestFixture::skoSensorIds_[2], true } },
    CInputDataPair{
      CMeasurement{ 4.00F, 10001U, TestFixture::skoSensorIds_[1], true },
      CMeasurement{ 4.02F, 10030U, TestFixture::skoSensorIds_[2], true } }
  };

  NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::TLabeledArray<float> oSignalFaults{ 0.60F };

  for (const auto& oPair : koInputDataPairs)
  {
    for (auto eFaultySignal : this->koSignalLabels_)
    {
      typename TestFixture::CRedundantInputData oInput;

      auto oFirstInput = oPair.first;
      this->SetHeadingSignalByLabel(TestFixture::CMagneticHeadingMonitorPolicyType::GetScalarSignalByLabel(oPair.first, eFaultySignal) + oSignalFaults[eFaultySignal], eFaultySignal, oFirstInput);

      oInput.Set(oFirstInput);
      oInput.Set(oPair.second);

      for (int iEpoch = 0; iEpoch < 20; ++iEpoch)
      {
        this->opMonitor_->RedundancyMonitor(oInput);
      }

      const auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);

      EXPECT_TRUE(oOutput.GetSignal(eFaultySignal).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eDetectionResults_, TestFixture::EDetectionResult::eFailure);
      EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eIsolationResults_, TestFixture::EIsolationResult::eUnavailable);
      EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eFaultySignal).uTimestampUs_, (oFirstInput.uTimestampUs_ + oPair.second.uTimestampUs_) / 2U);
      EXPECT_FLOAT_EQ(oOutput.GetSignal(eFaultySignal).fSignal_, 0.5F * (oFirstInput.fMagneticHeading_ + oPair.second.fMagneticHeading_));

      for (int iEpoch = 0; iEpoch < 25; ++iEpoch)
      {
        typename TestFixture::CRedundantInputData oRelaxedInput;
        oRelaxedInput.Set(oPair.first);
        oRelaxedInput.Set(oPair.second);
        this->opMonitor_->RedundancyMonitor(oRelaxedInput);
      }
    }
  }
}

/// ## Test design
///
/// The monitor is initialized. After the initialization the monitor receives sets of 3 valid and matching magnetic heading measurements.
///
/// ### Expected results
///
/// -# The monitor provides data from the primary magnetic heading source.
/// -# Detection status is "good".
/// -# Isolation status is "invalid".
/// -# Isolated sensor ID is "unknown".
TYPED_TEST(CMagneticHeadingMonitorTypedTest, RedundancyMonitorThreeValidInputsNoFailure)
{
  constexpr unsigned kuNumberOfEpochs = 3U;

  using CMeasurement = typename TestFixture::CMeasurement;

  const std::array<CMeasurement, kuNumberOfEpochs> koInputSensor1{
    CMeasurement{ 0.90F, 10000U, TestFixture::skoSensorIds_[0], true },
    CMeasurement{ 2.70F, 10121U, TestFixture::skoSensorIds_[0], true },
    CMeasurement{ 5.90F, 10019U, TestFixture::skoSensorIds_[0], true } };

  const std::array<CMeasurement, kuNumberOfEpochs> koInputSensor2{
    CMeasurement{ 0.92F, 10000U, TestFixture::skoSensorIds_[1], true },
    CMeasurement{ 2.69F, 10121U, TestFixture::skoSensorIds_[1], true },
    CMeasurement{ 5.88F, 10019U, TestFixture::skoSensorIds_[1], true } };

  const std::array<CMeasurement, kuNumberOfEpochs> koInputSensor3{
    CMeasurement{ 0.89F, 10000U, TestFixture::skoSensorIds_[2], true },
    CMeasurement{ 2.71F, 10121U, TestFixture::skoSensorIds_[2], true },
    CMeasurement{ 5.91F, 10019U, TestFixture::skoSensorIds_[2], true } };

  for (unsigned uEpoch = 0U; uEpoch < kuNumberOfEpochs; ++uEpoch)
  {
    typename TestFixture::CRedundantInputData oInput;
    oInput.Set(koInputSensor1[uEpoch]);
    oInput.Set(koInputSensor2[uEpoch]);
    oInput.Set(koInputSensor3[uEpoch]);

    const auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);

    for (auto eLabel : this->koSignalLabels_)
    {
      EXPECT_TRUE(oOutput.GetSignal(eLabel).bValid_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eDetectionResults_, TestFixture::EDetectionResult::eGood);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
      EXPECT_EQ(oOutput.GetSignal(eLabel).eSensorId_, koInputSensor1[uEpoch].eSensorId_);
      EXPECT_EQ(oOutput.GetSignal(eLabel).uTimestampUs_, koInputSensor1[uEpoch].uTimestampUs_);
      EXPECT_FLOAT_EQ(oOutput.GetSignal(eLabel).fSignal_, TestFixture::CMagneticHeadingMonitorPolicyType::GetScalarSignalByLabel(koInputSensor1[uEpoch], eLabel));
    }
  }
}

/// ## Test design
///
/// We feed the sensor monitor with a stream of 3 matching redundant measurements. A failure of one source
/// is simulated sequentially for every redundant source.
///
/// ### Expected output
///
/// The monitor shall successfully detect the simulated failure and correctly determine the faulty source.
TYPED_TEST(CMagneticHeadingMonitorTypedTest, RedundancyMonitorThreeValidInputsOneFailure)
{
  constexpr unsigned kuNumberOfDifferentInputs = 3U;

  using CMeasurement = typename TestFixture::CMeasurement;

  const std::array<CMeasurement, kuNumberOfDifferentInputs> koInputs{
    CMeasurement{ 0.70F, 33000U, NFusionLibCommon::ESensorId::eUnknown, true },
    CMeasurement{ 2.40F, 31021U, NFusionLibCommon::ESensorId::eUnknown, true },
    CMeasurement{ 5.30F, 30192U, NFusionLibCommon::ESensorId::eUnknown, true } };

  NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::TLabeledArray<float> oSignalFaults{ -0.30F };

  for (unsigned uInputIndex = 0U; uInputIndex < kuNumberOfDifferentInputs; ++uInputIndex)
  {
    for (auto eFailedSensor : TestFixture::skoSensorIds_)
    {
      typename TestFixture::CRedundantInputData oMatchingInput;

      auto oInput1 = koInputs[uInputIndex];
      auto oInput2 = koInputs[uInputIndex];
      auto oInput3 = koInputs[uInputIndex];

      oInput1.eSensorId_ = TestFixture::skoSensorIds_[0];
      oInput2.eSensorId_ = TestFixture::skoSensorIds_[1];
      oInput3.eSensorId_ = TestFixture::skoSensorIds_[2];

      oMatchingInput.Set(oInput1);
      oMatchingInput.Set(oInput2);
      oMatchingInput.Set(oInput3);

      for (auto eFaultySignal : this->koSignalLabels_)
      {
        auto oFailedInput = oMatchingInput.Get(eFailedSensor);
        this->SetHeadingSignalByLabel(TestFixture::CMagneticHeadingMonitorPolicyType::GetScalarSignalByLabel(oFailedInput, eFaultySignal) + oSignalFaults[eFaultySignal], eFaultySignal, oFailedInput);

        auto oFaultyInput = oMatchingInput;
        oFaultyInput.Set(oFailedInput);

        for (int iEpoch = 0; iEpoch < 20; ++iEpoch)
        {
          this->opMonitor_->RedundancyMonitor(oFaultyInput);
        }

        const auto oOutput = this->opMonitor_->RedundancyMonitor(oFaultyInput);

        EXPECT_TRUE(oOutput.GetSignal(eFaultySignal).bValid_);
        EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eDetectionResults_, TestFixture::EDetectionResult::eFailure);
        EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eIsolationResults_, TestFixture::EIsolationResult::eGood);
        EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eIsolatedSensor_, eFailedSensor);

        typename TestFixture::ERedundantSensorLabels eExpectedSensorLabel{ TestFixture::ERedundantSensorLabels::eSensor1 };

        if (TestFixture::CRedundantInputData::IndexOf(eFailedSensor) == TestFixture::ERedundantSensorLabels::eSensor1)
        {
          eExpectedSensorLabel = TestFixture::ERedundantSensorLabels::eSensor2;
        }

        const auto oExpectedOutput = oMatchingInput.Get(eExpectedSensorLabel);

        EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eSensorId_, oExpectedOutput.eSensorId_);
        EXPECT_EQ(oOutput.GetSignal(eFaultySignal).uTimestampUs_, oExpectedOutput.uTimestampUs_);
        EXPECT_FLOAT_EQ(oOutput.GetSignal(eFaultySignal).fSignal_, oExpectedOutput.fMagneticHeading_);

        for (int iEpoch = 0; iEpoch < 25; ++iEpoch)
        {
          this->opMonitor_->RedundancyMonitor(oMatchingInput);
        }
      }
    }
  }
}

/// ## Test design
///
/// We feed the sensor monitor with a stream of 3 matching redundant measurements. Simultaneous failures of 2 sources
/// are simulated sequentially for every combination.
///
/// ### Expected output
///
/// The monitor shall successfully detect the failures and fail to determine the faulty source.
TYPED_TEST(CMagneticHeadingMonitorTypedTest, RedundancyMonitorThreeValidInputsTwoFailures)
{
  constexpr unsigned kuNumberOfDifferentInputs = 3U;

  using CMeasurement = typename TestFixture::CMeasurement;

  const std::array<CMeasurement, kuNumberOfDifferentInputs> koInputs{
    CMeasurement{ 0.80F, 55000U, NFusionLibCommon::ESensorId::eUnknown, true },
    CMeasurement{ 2.20F, 52321U, NFusionLibCommon::ESensorId::eUnknown, true },
    CMeasurement{ 5.80F, 51292U, NFusionLibCommon::ESensorId::eUnknown, true } };

  NMagneticHeadingMonitorApi::SArrayLabeledByMagneticHeadingSignal::TLabeledArray<float> oSignalFaults{ 0.23F };

  for (unsigned uInputIndex = 0U; uInputIndex < kuNumberOfDifferentInputs; ++uInputIndex)
  {
    std::array<CMeasurement, 3> oInputArray;

    for (auto& orInput : oInputArray)
    {
      orInput = koInputs[uInputIndex];
    }

    oInputArray[0].eSensorId_ = TestFixture::skoSensorIds_[0];
    oInputArray[1].eSensorId_ = TestFixture::skoSensorIds_[1];
    oInputArray[2].eSensorId_ = TestFixture::skoSensorIds_[2];

    typename TestFixture::CRedundantInputData oMatchingInput;
    oMatchingInput.Set(oInputArray[0]);
    oMatchingInput.Set(oInputArray[1]);
    oMatchingInput.Set(oInputArray[2]);

    for (auto eNotFailedSensor : TestFixture::skoSensorIds_)
    {
      for (auto eFaultySignal : this->koSignalLabels_)
      {
        auto oFaultyInputs = oInputArray;
        float fSign{ 1.0F };

        for (auto& orInput : oFaultyInputs)
        {
          if (orInput.eSensorId_ != eNotFailedSensor)
          {
            this->SetHeadingSignalByLabel(orInput.fMagneticHeading_ + fSign * oSignalFaults[eFaultySignal], eFaultySignal, orInput);
            fSign = -fSign;
          }
        }

        typename TestFixture::CRedundantInputData oFaultyInput;
        oFaultyInput.Set(oFaultyInputs[0]);
        oFaultyInput.Set(oFaultyInputs[1]);
        oFaultyInput.Set(oFaultyInputs[2]);

        for (int iEpoch = 0; iEpoch < 20; ++iEpoch)
        {
          this->opMonitor_->RedundancyMonitor(oFaultyInput);
        }

        const auto oOutput = this->opMonitor_->RedundancyMonitor(oFaultyInput);

        EXPECT_TRUE(oOutput.GetSignal(eFaultySignal).bValid_);
        EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eDetectionResults_, TestFixture::EDetectionResult::eFailure);
        EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eIsolationResults_, TestFixture::EIsolationResult::eFailed);
        EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
        EXPECT_EQ(oOutput.GetSignal(eFaultySignal).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
        EXPECT_EQ(oOutput.GetSignal(eFaultySignal).uTimestampUs_, (oFaultyInputs[0].uTimestampUs_ + oFaultyInputs[1].uTimestampUs_ + oFaultyInputs[2].uTimestampUs_) / 3U);
        EXPECT_FLOAT_EQ(oOutput.GetSignal(eFaultySignal).fSignal_, (oFaultyInputs[0].fMagneticHeading_ + oFaultyInputs[1].fMagneticHeading_ + oFaultyInputs[2].fMagneticHeading_) / 3.0F);

        for (int iEpoch = 0; iEpoch < 25; ++iEpoch)
        {
          this->opMonitor_->RedundancyMonitor(oMatchingInput);
        }
      }
    }
  }
}

/// ## Test design
///
/// The preprocess function is called with fewer than two valid measurements.
///
/// ### Expected result
///
/// Input data is returned unchanged.
TYPED_TEST(CMagneticHeadingMonitorTypedTest, PreprocessInputDataLessThanTwoValidInputs)
{
  using CMeasurement = typename TestFixture::CMeasurement;

  typename TestFixture::CRedundantInputData oInput;

  auto oOutput = this->preprocessInputData(*this->opMonitor_, oInput);
  EXPECT_FALSE(oOutput.Get(TestFixture::skoSensorIds_[0]).bValid_);
  EXPECT_FALSE(oOutput.Get(TestFixture::skoSensorIds_[1]).bValid_);
  EXPECT_FALSE(oOutput.Get(TestFixture::skoSensorIds_[2]).bValid_);

  const CMeasurement koMeasurement{ 1.20F, 1000U, TestFixture::skoSensorIds_[1], true };
  oInput.Set(koMeasurement);

  oOutput = this->preprocessInputData(*this->opMonitor_, oInput);
  const auto koOutputMeasurement = oOutput.Get(TestFixture::skoSensorIds_[1]);

  EXPECT_TRUE(koOutputMeasurement.bValid_);
  EXPECT_EQ(koOutputMeasurement.eSensorId_, koMeasurement.eSensorId_);
  EXPECT_EQ(koOutputMeasurement.uTimestampUs_, koMeasurement.uTimestampUs_);
  EXPECT_FLOAT_EQ(koOutputMeasurement.fMagneticHeading_, koMeasurement.fMagneticHeading_);
}

/// ## Test design
///
/// Two valid measurements straddle the 0 and 2*pi boundary.
///
/// ### Expected result
///
/// The first valid measurement stays unchanged and the second one is adjusted to the nearest equivalent angle.
TYPED_TEST(CMagneticHeadingMonitorTypedTest, PreprocessInputDataTwoValidInputsWrapAround)
{
  using CMathConstants = NNavigationUtilities::CMathConstants;
  using CMeasurement = typename TestFixture::CMeasurement;

  typename TestFixture::CRedundantInputData oInput;
  const CMeasurement koFirstMeasurement{ 0.01F, 1000U, TestFixture::skoSensorIds_[0], true };
  const CMeasurement koSecondMeasurement{ CMathConstants::skfTwoPi_ - 0.02F, 1100U, TestFixture::skoSensorIds_[1], true };

  oInput.Set(koFirstMeasurement);
  oInput.Set(koSecondMeasurement);

  const auto oOutput = this->preprocessInputData(*this->opMonitor_, oInput);
  const auto koOutputFirst = oOutput.Get(TestFixture::skoSensorIds_[0]);
  const auto koOutputSecond = oOutput.Get(TestFixture::skoSensorIds_[1]);

  EXPECT_FLOAT_EQ(koOutputFirst.fMagneticHeading_, koFirstMeasurement.fMagneticHeading_);
  EXPECT_EQ(koOutputFirst.uTimestampUs_, koFirstMeasurement.uTimestampUs_);
  EXPECT_EQ(koOutputFirst.eSensorId_, koFirstMeasurement.eSensorId_);
  EXPECT_TRUE(koOutputFirst.bValid_);

  EXPECT_NEAR(koOutputSecond.fMagneticHeading_, -0.02F, 1e-5F);
  EXPECT_EQ(koOutputSecond.uTimestampUs_, koSecondMeasurement.uTimestampUs_);
  EXPECT_EQ(koOutputSecond.eSensorId_, koSecondMeasurement.eSensorId_);
  EXPECT_TRUE(koOutputSecond.bValid_);
}

/// ## Test design
///
/// Three valid measurements straddle the 0 and 2*pi boundary.
///
/// ### Expected result
///
/// The first valid measurement stays unchanged and subsequent measurements are adjusted to the nearest equivalent angles.
TYPED_TEST(CMagneticHeadingMonitorTypedTest, PreprocessInputDataThreeValidInputsWrapAround)
{
  using CMathConstants = NNavigationUtilities::CMathConstants;
  using CMeasurement = typename TestFixture::CMeasurement;

  typename TestFixture::CRedundantInputData oInput;
  oInput.Set(CMeasurement{ 0.01F, 1000U, TestFixture::skoSensorIds_[0], true });
  oInput.Set(CMeasurement{ CMathConstants::skfTwoPi_ - 0.02F, 1100U, TestFixture::skoSensorIds_[1], true });
  oInput.Set(CMeasurement{ 0.03F, 1200U, TestFixture::skoSensorIds_[2], true });

  const auto oOutput = this->preprocessInputData(*this->opMonitor_, oInput);

  EXPECT_FLOAT_EQ(oOutput.Get(TestFixture::skoSensorIds_[0]).fMagneticHeading_, 0.01F);
  EXPECT_NEAR(oOutput.Get(TestFixture::skoSensorIds_[1]).fMagneticHeading_, -0.02F, 1e-5F);
  EXPECT_FLOAT_EQ(oOutput.Get(TestFixture::skoSensorIds_[2]).fMagneticHeading_, 0.03F);
}

/// ## Test design
///
/// Two valid measurements straddle the 0 and 2*pi boundary without a failure.
///
/// ### Expected result
///
/// The monitor shall report a good result and select the higher-priority source instead of raising a false failure.
TYPED_TEST(CMagneticHeadingMonitorTypedTest, RedundancyMonitorTwoValidInputsNoFailureWrapAround)
{
  using CMathConstants = NNavigationUtilities::CMathConstants;
  using CMeasurement = typename TestFixture::CMeasurement;

  typename TestFixture::CRedundantInputData oInput;
  const auto koFirstMeasurement = CMeasurement{ CMathConstants::skfTwoPi_ - 0.01F, 1000U, TestFixture::skoSensorIds_[0], true };
  const auto koSecondMeasurement = CMeasurement{ 0.02F, 1100U, TestFixture::skoSensorIds_[1], true };

  oInput.Set(koFirstMeasurement);
  oInput.Set(koSecondMeasurement);

  const auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);
  const auto& korSignal = oOutput.GetSignal(TestFixture::EScalarSignals::eMagneticHeading);

  EXPECT_TRUE(korSignal.bValid_);
  EXPECT_EQ(korSignal.eDetectionResults_, TestFixture::EDetectionResult::eGood);
  EXPECT_EQ(korSignal.eIsolationResults_, TestFixture::EIsolationResult::eInvalid);
  EXPECT_EQ(korSignal.eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
  EXPECT_EQ(korSignal.eSensorId_, koFirstMeasurement.eSensorId_);
  EXPECT_EQ(korSignal.uTimestampUs_, koFirstMeasurement.uTimestampUs_);
  EXPECT_FLOAT_EQ(korSignal.fSignal_, koFirstMeasurement.fMagneticHeading_);
}

/// ## Test design
///
/// Two valid measurements straddle the 0 and 2*pi boundary and one of them is faulty.
///
/// ### Expected result
///
/// The monitor shall detect the failure, fail isolation, and provide a normalized average heading in the canonical range.
TYPED_TEST(CMagneticHeadingMonitorTypedTest, RedundancyMonitorTwoValidInputsWithFailureWrapAroundNormalizedOutput)
{
  using CMathConstants = NNavigationUtilities::CMathConstants;
  using CMeasurement = typename TestFixture::CMeasurement;

  const auto koFirstMeasurement = CMeasurement{ CMathConstants::skfTwoPi_ - 0.01F, 1000U, TestFixture::skoSensorIds_[0], true };
  auto oSecondMeasurement = CMeasurement{ 0.02F, 1100U, TestFixture::skoSensorIds_[1], true };
  oSecondMeasurement.fMagneticHeading_ += 0.60F;

  typename TestFixture::CRedundantInputData oInput;
  oInput.Set(koFirstMeasurement);
  oInput.Set(oSecondMeasurement);

  for (int iEpoch = 0; iEpoch < 20; ++iEpoch)
  {
    this->opMonitor_->RedundancyMonitor(oInput);
  }

  const auto oPreprocessedInput = this->preprocessInputData(*this->opMonitor_, oInput);
  const float kfExpectedNormalizedAverage = TestFixture::NormalizeHeading(0.5F * (oPreprocessedInput.Get(TestFixture::skoSensorIds_[0]).fMagneticHeading_ +
                                                                                  oPreprocessedInput.Get(TestFixture::skoSensorIds_[1]).fMagneticHeading_));

  const auto oOutput = this->opMonitor_->RedundancyMonitor(oInput);
  const auto& korSignal = oOutput.GetSignal(TestFixture::EScalarSignals::eMagneticHeading);

  EXPECT_TRUE(korSignal.bValid_);
  EXPECT_EQ(korSignal.eDetectionResults_, TestFixture::EDetectionResult::eFailure);
  EXPECT_EQ(korSignal.eIsolationResults_, TestFixture::EIsolationResult::eUnavailable);
  EXPECT_EQ(korSignal.eIsolatedSensor_, NFusionLibCommon::ESensorId::eUnknown);
  EXPECT_EQ(korSignal.eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
  EXPECT_EQ(korSignal.uTimestampUs_, (koFirstMeasurement.uTimestampUs_ + oSecondMeasurement.uTimestampUs_) / 2U);
  EXPECT_GE(korSignal.fSignal_, 0.0F);
  EXPECT_LT(korSignal.fSignal_, CMathConstants::skfTwoPi_);
  EXPECT_FLOAT_EQ(korSignal.fSignal_, kfExpectedNormalizedAverage);
}
