/// @file CButterworthLowPassFilter2UT.cpp
/// @brief Unit tests for the second-order Butterworth low-pass filter.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"

#include <array>
#include <limits>

#include "CButterworthLowPassFilter2.h"

class CButterworthLowPassFilter2Test : public ::testing::Test
{
protected:
  using CFilter = CButterworthLowPassFilter2;
  using SCoefficients = CFilter::SCoefficients;
  using SFilterState = CFilter::SFilterState;

  static SCoefficients getCoefficients(const CFilter& oFilter)
  {
    return oFilter.oCoefficients_;
  }

  static SFilterState getState(const CFilter& oFilter)
  {
    return oFilter.oState_;
  }

  static bool isInitialized(const CFilter& oFilter)
  {
    return oFilter.bIsInitialized_;
  }

  static void setFilteredSignal(CFilter& oFilter, float fFilteredSignal)
  {
    oFilter.fFilteredSignal_ = fFilteredSignal;
  }

  static void setCoefficients(CFilter& oFilter, const SCoefficients& korCoefficients)
  {
    oFilter.oCoefficients_ = korCoefficients;
  }

  static void setState(CFilter& oFilter, const SFilterState& korState)
  {
    oFilter.oState_ = korState;
  }

  static void setInitialized(CFilter& oFilter, bool bIsInitialized)
  {
    oFilter.bIsInitialized_ = bIsInitialized;
  }

  static SCoefficients computeCoefficients(float fCutoffFrequencyHz, float fSamplingFrequencyHz)
  {
    return CFilter::computeCoefficients(fCutoffFrequencyHz, fSamplingFrequencyHz);
  }

  static SFilterState initializeStateWithoutTransient(float fInputValue, const SCoefficients& korCoefficients)
  {
    return CFilter::initializeStateWithoutTransient(fInputValue, korCoefficients);
  }
};

struct SComputeCoefficientsTestInput
{
  float fCutoffFrequencyHz_;
  float fSamplingFrequencyHz_;
  float fB0_;
  float fB1_;
  float fB2_;
  float fA1_;
  float fA2_;
};

class CButterworthLowPassFilter2ComputeCoefficientsTest
  : public CButterworthLowPassFilter2Test
  , public ::testing::WithParamInterface<SComputeCoefficientsTestInput>
{
};

struct SInitializeStateWithoutTransientTestInput
{
  float fInputValue_;
  float fB0_;
  float fB1_;
  float fB2_;
  float fA1_;
  float fA2_;
};

class CButterworthLowPassFilter2InitializeStateWithoutTransientTest
  : public CButterworthLowPassFilter2Test
  , public ::testing::WithParamInterface<SInitializeStateWithoutTransientTestInput>
{
};

/// ## Test design
/// The test verifies the function @ref CButterworthLowPassFilter2::computeCoefficients().
///
/// ### Test inputs
/// Cutoff frequency and sampling frequency pairs (cutoff, sampling):
/// -# (20, 100)
/// -# (10, 22)
/// -# (0.5, 10.25)
/// -# (55.68, 223.14)
/// -# (3.7 - 0.0001, 7.4)
/// -# (500 - 0.01, 1000)
/// -# (0.01, 10)
///
/// ### Expected per-input results
/// Coeffiicients of the IIR filter:
/// -# b_0 = 0.2066F, b_1 = 0.4131F, b_2 = 0.2066F, a_1 = -0.3695F, a_2 = 0.1958F
/// -# b_0 = 0.8170F, b_1 = 1.6340F, b_2 = 0.8170F, a_1 = 1.6002F, a_2 = 0.6678F
/// -# b_0 = 0.019205F, b_1 = 0.038409F, b_2 = 0.019205F, a_1 = -1.5715F, a_2 = 0.6483F
/// -# b_0 = 0.2920F, b_1 = 0.5841F, b_2 = 0.2920F, a_1 = -3.4639e-03F, a_2 = 1.7157e-01F
/// -# b_0 = 0.9999F, b_1 = 1.9999F, b_2 = 0.9999F, a_1 = 1.9999F, a_2 = 0.9999F
/// -# b_0 = 1.0000F, b_1 = 1.9999F, b_2 = 1.0000F, a_1 = 1.9999F, a_2 = 0.9999F
/// -# b_0 = 9.8259e-06F, b_1 = 1.9652e-05F, b_2 = 9.8259e-06F, a_1 = -1.9911F, a_2 = 0.9912F
TEST_P(CButterworthLowPassFilter2ComputeCoefficientsTest, computeCoefficients)
{
  constexpr float kfCoefficientToleranceFactor = 3e-4F;
  const SComputeCoefficientsTestInput koTestInput = GetParam();
  const SCoefficients koCoefficients = computeCoefficients(koTestInput.fCutoffFrequencyHz_, koTestInput.fSamplingFrequencyHz_);

  EXPECT_NEAR(koCoefficients.fB0_, koTestInput.fB0_, std::abs(koTestInput.fB0_) * kfCoefficientToleranceFactor);
  EXPECT_NEAR(koCoefficients.fB1_, koTestInput.fB1_, std::abs(koTestInput.fB1_) * kfCoefficientToleranceFactor);
  EXPECT_NEAR(koCoefficients.fB2_, koTestInput.fB2_, std::abs(koTestInput.fB2_) * kfCoefficientToleranceFactor);
  EXPECT_NEAR(koCoefficients.fA1_, koTestInput.fA1_, std::abs(koTestInput.fA1_) * kfCoefficientToleranceFactor);
  EXPECT_NEAR(koCoefficients.fA2_, koTestInput.fA2_, std::abs(koTestInput.fA2_) * kfCoefficientToleranceFactor);
}

INSTANTIATE_TEST_SUITE_P(
  CButterworthLowPassFilter2,
  CButterworthLowPassFilter2ComputeCoefficientsTest,
  ::testing::Values(
    SComputeCoefficientsTestInput{ 20.0F, 100.0F, 0.2066F, 0.4131F, 0.2066F, -0.3695F, 0.1958F },
    SComputeCoefficientsTestInput{ 10.0F, 22.0F, 0.8170F, 1.6340F, 0.8170F, 1.6002F, 0.6678F },
    SComputeCoefficientsTestInput{ 0.5F, 10.25F, 0.019205F, 0.038409F, 0.019205F, -1.5715F, 0.6483F },
    SComputeCoefficientsTestInput{ 55.68F, 223.14F, 0.2920F, 0.5841F, 0.2920F, -3.4639e-03F, 1.7157e-01F },
    SComputeCoefficientsTestInput{ 3.7F - 0.0001F, 7.4F, 0.9999F, 1.9999F, 0.9999F, 1.9999F, 0.9999F },
    SComputeCoefficientsTestInput{ 500.0F - 0.01F, 1000.0F, 1.0000F, 1.9999F, 1.0000F, 1.9999F, 0.9999F },
    SComputeCoefficientsTestInput{ 0.01F, 10.0F, 9.8259e-06F, 1.9652e-05F, 9.8259e-06F, -1.9911F, 0.9912F }
  ));

/// ## Test design
/// The test verifies the function @ref CButterworthLowPassFilter2::initializeStateWithoutTransient().
///
/// ### Test inputs
/// Pair of input value and filter coefficients (input, coefficients):
/// -# (1.0, b_0 = 0.57F, b_1 = 1.25F, b_2 = 10.125F, a_1 = -1.5F, a_2 = 7.25F)
/// -# (-8.5, b_0 = 0.2F, b_1 = 0.1F, b_2 = 0.05F, a_1 = -0.3F, a_2 = 0.1F)
/// -# (10.25, b_0 = 0.01F, b_1 = 0.005F, b_2 = 0.0025F, a_1 = -0.05F, a_2 = 0.01F)
/// -# (-33.66, b_0 = 0.8F, b_1 = 0.4F, b_2 = 0.2F, a_1 = -0.6F, a_2 = 0.3F)
///
/// ### Expected results
/// -# The state variables fInput1_ and fInput2_ SHALL be set to the provided input value.
/// -# The state variables fOutput1_ and fOutput2_ are equal to (b_0 + b_1 + b_2) / (1 + a_1 + a_2) * (input value).
TEST_P(CButterworthLowPassFilter2InitializeStateWithoutTransientTest, initializeStateWithoutTransient)
{
  const SInitializeStateWithoutTransientTestInput koTestInput = GetParam();
  SCoefficients oCoefficients;
  oCoefficients.fB0_ = koTestInput.fB0_;
  oCoefficients.fB1_ = koTestInput.fB1_;
  oCoefficients.fB2_ = koTestInput.fB2_;
  oCoefficients.fA1_ = koTestInput.fA1_;
  oCoefficients.fA2_ = koTestInput.fA2_;

  const SFilterState koState = initializeStateWithoutTransient(koTestInput.fInputValue_, oCoefficients);
  const float kfExpectedOutput = ((oCoefficients.fB0_ + oCoefficients.fB1_ + oCoefficients.fB2_) /
                                  (1.0F + oCoefficients.fA1_ + oCoefficients.fA2_)) *
                                 koTestInput.fInputValue_;

  EXPECT_FLOAT_EQ(koState.fInput1_, koTestInput.fInputValue_);
  EXPECT_FLOAT_EQ(koState.fInput2_, koTestInput.fInputValue_);
  EXPECT_FLOAT_EQ(koState.fOutput1_, kfExpectedOutput);
  EXPECT_FLOAT_EQ(koState.fOutput2_, kfExpectedOutput);
}

INSTANTIATE_TEST_SUITE_P(
  CButterworthLowPassFilter2,
  CButterworthLowPassFilter2InitializeStateWithoutTransientTest,
  ::testing::Values(
    SInitializeStateWithoutTransientTestInput{ 1.0F, 0.57F, 1.25F, 10.125F, -1.5F, 7.25F },
    SInitializeStateWithoutTransientTestInput{ -8.5F, 0.2F, 0.1F, 0.05F, -0.3F, 0.1F },
    SInitializeStateWithoutTransientTestInput{ 10.25F, 0.01F, 0.005F, 0.0025F, -0.05F, 0.01F },
    SInitializeStateWithoutTransientTestInput{ -33.66F, 0.8F, 0.4F, 0.2F, -0.6F, 0.3F }
  ));

/// ## Test design
/// -# Construct a default filter object
/// -# Verify the following default values of the filter member variables:
///   -# Coefficients: b_0 = 1.0F, b_1 = 0.0F, b_2 = 0.0F, a_1 = 0.0F, a_2 = 0.0F
///   -# State: fInput1_ = 0.0F, fInput2_ = 0.0F
///   -# Filtered signal: 0.0F
///   -# Initialization flag: false 
TEST_F(CButterworthLowPassFilter2Test, DefaultConstructor)
{
  const CFilter oFilter;
  const SCoefficients koCoefficients = getCoefficients(oFilter);
  const SFilterState koState = getState(oFilter);

  EXPECT_FLOAT_EQ(koCoefficients.fB0_, 1.0F);
  EXPECT_FLOAT_EQ(koCoefficients.fB1_, 0.0F);
  EXPECT_FLOAT_EQ(koCoefficients.fB2_, 0.0F);
  EXPECT_FLOAT_EQ(koCoefficients.fA1_, 0.0F);
  EXPECT_FLOAT_EQ(koCoefficients.fA2_, 0.0F);

  EXPECT_FLOAT_EQ(koState.fInput1_, 0.0F);
  EXPECT_FLOAT_EQ(koState.fInput2_, 0.0F);
  EXPECT_FLOAT_EQ(koState.fOutput1_, 0.0F);
  EXPECT_FLOAT_EQ(koState.fOutput2_, 0.0F);

  EXPECT_FLOAT_EQ(oFilter.Get(), 0.0F);
  EXPECT_FALSE(isInitialized(oFilter));
}

/// ## Test design
/// -# Construct a default filter object.
/// -# Verify that Get() returns 0.0F before any samples are added.
/// -# Set the filtered signal to several plausible arbitrary values and verify Get() returns each value.
///
/// ### Expected results
/// Get() SHALL return the filtered signal value set for the test.
TEST_F(CButterworthLowPassFilter2Test, Getter)
{
  const std::array<float, 4> koInputs{ 1.25F, -3.5F, 0.0F, 4.75F };
  CFilter oFilter;

  EXPECT_FLOAT_EQ(oFilter.Get(), 0.0F);

  for (const float kfInput : koInputs)
  {
    setFilteredSignal(oFilter, kfInput);
    EXPECT_EQ(oFilter.Get(), kfInput);
  }
}

/// ## Test design
/// The test verifies the behavior of Reset().
///
/// ### Test procedure
/// -# Construct a configured filter object (fc = 10 Hz, fs = 100 Hz).
/// -# Call Add() several times to produce a non-trivial initialized state and non-zero output.
/// -# Record the filter coefficients.
/// -# Call Reset().
/// -# Verify the post-reset observable state.
/// -# Call Add() once more to verify that the filter is re-usable after Reset().
///
/// ### Expected results
/// After Reset():
/// -# Get() SHALL return 0.0F.
/// -# The filter SHALL be uninitialized.
/// -# The filter coefficients SHALL be unchanged.
/// -# The internal state registers (fInput1_, fInput2_, fOutput1_, fOutput2_) are intentionally
///    not asserted: the Reset() spec does not require clearing them, and they are unconditionally
///    overwritten by Add() Case 1 (initializeStateWithoutTransient()) before first use in the
///    recurrence. Non-zero residual state after Reset() is therefore behaviorally dead.
///
/// After the subsequent Add():
/// -# The filter SHALL be initialized.
/// -# Get() SHALL return a value within 5e-4F of the input.
///    Rationale: DC gain = 1 (Butterworth), so the first output after re-initialization
///    equals the input in exact arithmetic. The tolerance accounts for single-precision
///    coefficient rounding (see AddInitializesOnFirstCall for the detailed rationale).
TEST_F(CButterworthLowPassFilter2Test, Reset)
{
  CFilter oFilter(10.0F, 100.0F);

  oFilter.Add(2.0F);
  oFilter.Add(-1.0F);
  oFilter.Add(3.5F);

  ASSERT_TRUE(isInitialized(oFilter));
  ASSERT_NE(oFilter.Get(), 0.0F);

  const SCoefficients koCoefficientsBeforeReset = getCoefficients(oFilter);

  oFilter.Reset();

  EXPECT_FALSE(isInitialized(oFilter));
  EXPECT_FLOAT_EQ(oFilter.Get(), 0.0F);

  const SCoefficients koCoefficientsAfterReset = getCoefficients(oFilter);
  EXPECT_FLOAT_EQ(koCoefficientsAfterReset.fB0_, koCoefficientsBeforeReset.fB0_);
  EXPECT_FLOAT_EQ(koCoefficientsAfterReset.fB1_, koCoefficientsBeforeReset.fB1_);
  EXPECT_FLOAT_EQ(koCoefficientsAfterReset.fB2_, koCoefficientsBeforeReset.fB2_);
  EXPECT_FLOAT_EQ(koCoefficientsAfterReset.fA1_, koCoefficientsBeforeReset.fA1_);
  EXPECT_FLOAT_EQ(koCoefficientsAfterReset.fA2_, koCoefficientsBeforeReset.fA2_);

  constexpr float kfReinitInput = 5.0F;
  oFilter.Add(kfReinitInput);

  EXPECT_TRUE(isInitialized(oFilter));
  EXPECT_NEAR(oFilter.Get(), kfReinitInput, 5e-4F);
}

struct SAddInitTestInput
{
  float fCutoffFrequencyHz_;
  float fSamplingFrequencyHz_;
  float fFirstInput_;
};

class CButterworthLowPassFilter2AddInitTest
  : public CButterworthLowPassFilter2Test
  , public ::testing::WithParamInterface<SAddInitTestInput>
{
};

/// ## Test design
/// The test verifies that the first call to Add() initializes the filter.
///
/// ### Test procedure
/// -# Construct a configured filter object.
/// -# Verify that Get() returns 0.0F and the filter is not initialized.
/// -# Call Add() once with a constant input value @f$ x_0 @f$.
/// -# Verify that the filter is initialized, Get() returns @f$ x_0 @f$, and the
///    internal state is set to the steady-state condition for that input.
///
/// ### Rationale for expected output
/// The DC gain of a 2nd order Butterworth low-pass filter is 1. Therefore the steady-state
/// output for a constant input @f$ x_0 @f$ is @f$ y_\infty = x_0 @f$. Because initialization
/// sets all state registers to the steady-state condition, the first filtered output is also @f$ x_0 @f$.
///
/// ### Test inputs
/// Cutoff frequency, sampling frequency, first input value (fc [Hz], fs [Hz], x0):
/// -# (10, 100, 2.0)
/// -# (20, 200, -5.0)
/// -# (1, 50, 10.0)
///
/// ### Expected results
/// -# Get() SHALL return a value within 5e-4F of @f$ x_0 @f$. The DC gain of a 2nd order
///    Butterworth filter is exactly 1 in real arithmetic, but single-precision coefficient
///    rounding introduces an error that grows as the normalized cutoff frequency decreases
///    (small coefficient sums lose precision). The tolerance covers the worst case in the
///    test parameter set (fc=1 Hz, fs=50 Hz).
/// -# The input state registers SHALL satisfy: fInput1_ = fInput2_ = @f$ x_0 @f$ (exact).
/// -# The output state registers SHALL satisfy: fOutput1_ ≈ fOutput2_ ≈ @f$ x_0 @f$ (within 5e-4F).
TEST_P(CButterworthLowPassFilter2AddInitTest, AddInitializesOnFirstCall)
{
  const SAddInitTestInput koTestInput = GetParam();
  CFilter oFilter(koTestInput.fCutoffFrequencyHz_, koTestInput.fSamplingFrequencyHz_);

  EXPECT_FLOAT_EQ(oFilter.Get(), 0.0F);
  EXPECT_FALSE(isInitialized(oFilter));

  oFilter.Add(koTestInput.fFirstInput_);

  constexpr float kfInitOutputTolerance = 5e-4F;

  EXPECT_TRUE(isInitialized(oFilter));
  EXPECT_NEAR(oFilter.Get(), koTestInput.fFirstInput_, kfInitOutputTolerance);

  const SFilterState koState = getState(oFilter);
  EXPECT_FLOAT_EQ(koState.fInput1_, koTestInput.fFirstInput_);
  EXPECT_FLOAT_EQ(koState.fInput2_, koTestInput.fFirstInput_);
  EXPECT_NEAR(koState.fOutput1_, koTestInput.fFirstInput_, kfInitOutputTolerance);
  EXPECT_NEAR(koState.fOutput2_, koTestInput.fFirstInput_, kfInitOutputTolerance);
}

INSTANTIATE_TEST_SUITE_P(
  CButterworthLowPassFilter2,
  CButterworthLowPassFilter2AddInitTest,
  ::testing::Values(
    SAddInitTestInput{ 10.0F, 100.0F,  2.0F },
    SAddInitTestInput{ 20.0F, 200.0F, -5.0F },
    SAddInitTestInput{  1.0F,  50.0F, 10.0F }
  ));

struct SAddRecurrenceTestInput
{
  float fCutoffFrequencyHz_;
  float fSamplingFrequencyHz_;
  float fInitialInput_;
  std::array<float, 4> oInputs_;
  std::array<float, 4> oExpectedOutputs_; ///< Reference values pre-computed with Octave butter() and direct-form-I simulation.
};

class CButterworthLowPassFilter2AddRecurrenceTest
  : public CButterworthLowPassFilter2Test
  , public ::testing::WithParamInterface<SAddRecurrenceTestInput>
{
};

/// ## Test design
/// The test verifies that successive calls to Add() update the filter output according to
/// the direct-form-I recurrence (Case 2 of Add()).
///
/// ### Test procedure
/// -# Construct a configured filter object.
/// -# Call Add() once with fInitialInput_ to trigger initialization (Case 1 is covered by AddInitializesOnFirstCall).
/// -# For each subsequent input in oInputs_, call Add() and compare Get() against the
///    pre-computed reference value from oExpectedOutputs_.
///
/// ### Reference values
/// Expected outputs were pre-computed in Octave using @c butter() to obtain double-precision
/// coefficients, followed by a manual direct-form-I simulation. Tolerance accounts for the
/// difference between double-precision Octave coefficients and the single-precision
/// coefficients used by the filter.
///
/// ### Test inputs
/// Cutoff frequency, sampling frequency, initial input, subsequent input sequence (fc [Hz], fs [Hz], x0, inputs):
/// -# (10, 100, 2.0, [-1.0, 3.5, -0.5, 1.0])
/// -# (5, 50, -3.0, [0.0, 1.5, -2.5, 4.0])
///
/// ### Expected outputs per test case
/// -# [1.7976342F, 1.4651511F, 1.3035769F, 1.1212397F]
/// -# [-2.7976342F, -2.0604194F, -1.1664237F, -0.4489275F]
TEST_P(CButterworthLowPassFilter2AddRecurrenceTest, AddUpdatesOutputByRecurrence)
{
  constexpr float kfOutputTolerance = 1e-4F;
  const SAddRecurrenceTestInput koTestInput = GetParam();
  CFilter oFilter(koTestInput.fCutoffFrequencyHz_, koTestInput.fSamplingFrequencyHz_);

  oFilter.Add(koTestInput.fInitialInput_);

  for (size_t uIndex = 0U; uIndex < koTestInput.oInputs_.size(); ++uIndex)
  {
    oFilter.Add(koTestInput.oInputs_[uIndex]);
    EXPECT_NEAR(oFilter.Get(), koTestInput.oExpectedOutputs_[uIndex], kfOutputTolerance);
  }
}

INSTANTIATE_TEST_SUITE_P(
  CButterworthLowPassFilter2,
  CButterworthLowPassFilter2AddRecurrenceTest,
  ::testing::Values(
    SAddRecurrenceTestInput{ 10.0F, 100.0F,  2.0F, { -1.0F, 3.5F, -0.5F, 1.0F }, { 1.7976342F,  1.4651511F,  1.3035769F, 1.1212397F } },
    SAddRecurrenceTestInput{  5.0F,  50.0F, -3.0F, {  0.0F, 1.5F, -2.5F, 4.0F }, { -2.7976342F, -2.0604194F, -1.1664237F, -0.4489275F } }
  ));

struct SConstructorNormalCaseTestInput
{
  float fCutoffFrequencyHz_;
  float fSamplingFrequencyHz_;
};

class CButterworthLowPassFilter2ConstructorNormalCaseTest
  : public CButterworthLowPassFilter2Test
  , public ::testing::WithParamInterface<SConstructorNormalCaseTestInput>
{
};

struct SConfigureNormalCaseTestInput
{
  float fCutoffFrequencyHz_;
  float fSamplingFrequencyHz_;
};

class CButterworthLowPassFilter2ConfigureNormalCaseTest
  : public CButterworthLowPassFilter2Test
  , public ::testing::WithParamInterface<SConfigureNormalCaseTestInput>
{
};

/// ## Test design
///
/// ### Test inputs
/// Cutoff frequency and sampling frequency pairs (cutoff, sampling):
/// -# (12, 60)
/// -# (5.5, 80)
/// -# (1.2, 30)
///
/// ### Expected results
/// -# The initialization flag SHALL be false.
/// -# The filtered signal SHALL be 0.0F.
/// -# All the filter states SHALL be zero.
/// -# The filter coefficients SHALL be equal to the values computed by the helper function @ref CButterworthLowPassFilter2::computeCoefficients()
///    for the provided cutoff and sampling frequencies.
TEST_P(CButterworthLowPassFilter2ConstructorNormalCaseTest, ConstructorWithConfigurationNormalCase)
{
  const SConstructorNormalCaseTestInput koTestInput = GetParam();
  CFilter oFilter(koTestInput.fCutoffFrequencyHz_, koTestInput.fSamplingFrequencyHz_);
  const SCoefficients koCoefficients = getCoefficients(oFilter);
  const SFilterState koState = getState(oFilter);
  const SCoefficients koExpectedCoefficients = computeCoefficients(koTestInput.fCutoffFrequencyHz_, koTestInput.fSamplingFrequencyHz_);

  EXPECT_FALSE(isInitialized(oFilter));
  EXPECT_FLOAT_EQ(oFilter.Get(), 0.0F);

  EXPECT_FLOAT_EQ(koState.fInput1_, 0.0F);
  EXPECT_FLOAT_EQ(koState.fInput2_, 0.0F);
  EXPECT_FLOAT_EQ(koState.fOutput1_, 0.0F);
  EXPECT_FLOAT_EQ(koState.fOutput2_, 0.0F);

  EXPECT_FLOAT_EQ(koCoefficients.fB0_, koExpectedCoefficients.fB0_);
  EXPECT_FLOAT_EQ(koCoefficients.fB1_, koExpectedCoefficients.fB1_);
  EXPECT_FLOAT_EQ(koCoefficients.fB2_, koExpectedCoefficients.fB2_);
  EXPECT_FLOAT_EQ(koCoefficients.fA1_, koExpectedCoefficients.fA1_);
  EXPECT_FLOAT_EQ(koCoefficients.fA2_, koExpectedCoefficients.fA2_);
}

INSTANTIATE_TEST_SUITE_P(
  CButterworthLowPassFilter2,
  CButterworthLowPassFilter2ConstructorNormalCaseTest,
  ::testing::Values(
    SConstructorNormalCaseTestInput{ 22.0F, 100.0F },
    SConstructorNormalCaseTestInput{ 77.35F, 222.21F },
    SConstructorNormalCaseTestInput{ 0.1F, 20.7F }
  ));

/// ## Test design
///
/// ### Test inputs
/// Cutoff frequency and sampling frequency pairs (cutoff, sampling):
/// -# (12, 60.6)
/// -# (5.5, 80.33)
/// -# (1.2, 30.25)
///
/// ### Expected results
/// -# The initialization flag SHALL be false.
/// -# The filtered signal SHALL be 0.0F.
/// -# All the filter states SHALL be zero.
/// -# The filter coefficients SHALL be equal to the values computed by the helper function @ref CButterworthLowPassFilter2::computeCoefficients()
///    for the provided cutoff and sampling frequencies.
TEST_P(CButterworthLowPassFilter2ConfigureNormalCaseTest, ConfigureNormalCase)
{
  const SConfigureNormalCaseTestInput koTestInput = GetParam();
  CFilter oFilter;

  oFilter.Configure(koTestInput.fCutoffFrequencyHz_, koTestInput.fSamplingFrequencyHz_);

  const SCoefficients koCoefficients = getCoefficients(oFilter);
  const SFilterState koState = getState(oFilter);
  const SCoefficients koExpectedCoefficients = computeCoefficients(koTestInput.fCutoffFrequencyHz_, koTestInput.fSamplingFrequencyHz_);

  EXPECT_FALSE(isInitialized(oFilter));
  EXPECT_FLOAT_EQ(oFilter.Get(), 0.0F);

  EXPECT_FLOAT_EQ(koState.fInput1_, 0.0F);
  EXPECT_FLOAT_EQ(koState.fInput2_, 0.0F);
  EXPECT_FLOAT_EQ(koState.fOutput1_, 0.0F);
  EXPECT_FLOAT_EQ(koState.fOutput2_, 0.0F);

  EXPECT_FLOAT_EQ(koCoefficients.fB0_, koExpectedCoefficients.fB0_);
  EXPECT_FLOAT_EQ(koCoefficients.fB1_, koExpectedCoefficients.fB1_);
  EXPECT_FLOAT_EQ(koCoefficients.fB2_, koExpectedCoefficients.fB2_);
  EXPECT_FLOAT_EQ(koCoefficients.fA1_, koExpectedCoefficients.fA1_);
  EXPECT_FLOAT_EQ(koCoefficients.fA2_, koExpectedCoefficients.fA2_);
}

INSTANTIATE_TEST_SUITE_P(
  CButterworthLowPassFilter2,
  CButterworthLowPassFilter2ConfigureNormalCaseTest,
  ::testing::Values(
    SConfigureNormalCaseTestInput{ 12.0F, 60.6F },
    SConfigureNormalCaseTestInput{ 5.5F, 80.33F },
    SConfigureNormalCaseTestInput{ 1.2F, 30.25F }
  ));

struct SConfigureDeathTestInput
{
  float fCutoffFrequencyHz_;
  float fSamplingFrequencyHz_;
};

class CButterworthLowPassFilter2ConfigureDeathTest
  : public CButterworthLowPassFilter2Test
  , public ::testing::WithParamInterface<SConfigureDeathTestInput>
{
};

/// ## Test design
/// ### Test inputs
/// Cutoff frequency and sampling frequency pairs (cutoff, sampling):
///   -# (NaN, 1)
///   -# (1, NaN)
///   -# (Inf, 100)
///   -# (100, Inf)
///   -# (0, 5)
///   -# (-0.1, 50)
///   -# (25, 0)
///   -# (25, -0.5)
///   -# (60, 100)
///   -# (50.1, 100)
///   -# (2.2, -10)
///   -# (-3.4, 30)
///   -# (150, 200)
///   -# (120, 200)
///   -# (0.01, 0)
///
/// ### Expected results
/// Configure SHALL assert.
TEST_P(CButterworthLowPassFilter2ConfigureDeathTest, ConfigureDeathTest)
{
  const SConfigureDeathTestInput koTestInput = GetParam();
  CFilter oFilter;

  EXPECT_DEATH(oFilter.Configure(koTestInput.fCutoffFrequencyHz_, koTestInput.fSamplingFrequencyHz_), "");
}

INSTANTIATE_TEST_SUITE_P(
  CButterworthLowPassFilter2,
  CButterworthLowPassFilter2ConfigureDeathTest,
  ::testing::Values(
    SConfigureDeathTestInput{ std::numeric_limits<float>::quiet_NaN(), 1.0F },
    SConfigureDeathTestInput{ 1.0F, std::numeric_limits<float>::quiet_NaN() },
    SConfigureDeathTestInput{ std::numeric_limits<float>::infinity(), 100.0F },
    SConfigureDeathTestInput{ 100.0F, std::numeric_limits<float>::infinity() },
    SConfigureDeathTestInput{ 0.0F, 5.0F },
    SConfigureDeathTestInput{ -0.1F, 50.0F },
    SConfigureDeathTestInput{ 25.0F, 0.0F },
    SConfigureDeathTestInput{ 25.0F, -0.5F },
    SConfigureDeathTestInput{ 60.0F, 100.0F },
    SConfigureDeathTestInput{ 50.1F, 100.0F },
    SConfigureDeathTestInput{ 2.2F, -10.0F },
    SConfigureDeathTestInput{ -3.4F, 30.0F },
    SConfigureDeathTestInput{ 150.0F, 200.0F },
    SConfigureDeathTestInput{ 120.0F, 200.0F },
    SConfigureDeathTestInput{ 0.01F, 0.0F }
  ));

struct SConstructorDeathTestInput
{
  float fCutoffFrequencyHz_;
  float fSamplingFrequencyHz_;
};

class CButterworthLowPassFilter2ConstructorDeathTest
  : public CButterworthLowPassFilter2Test
  , public ::testing::WithParamInterface<SConstructorDeathTestInput>
{
};

/// ## Test design
/// ### Test inputs
/// Cutoff frequency and sampling frequency pairs (cutoff, sampling):
///   -# (NaN, NaN)
///   -# (Inf, Inf)
///   -# (10, NaN)
///   -# (NaN, 20)
///   -# (15, Inf)
///   -# (Inf, 25)
///   -# (0, 201.2)
///   -# (-0.001, 50)
///   -# (-25.88, 99.44)
///   -# (2, 0)
///   -# (3.5, -0.0001)
///   -# (4.2, -100)
///   -# (33.31, 66.6)
///   -# (55.5, 20)
///   -# (405, 802.1)
///
/// ### Expected results
/// The constructor SHALL assert.
TEST_P(CButterworthLowPassFilter2ConstructorDeathTest, ConstructorDeathTest)
{
  const SConstructorDeathTestInput koTestInput = GetParam();
  EXPECT_DEATH(CFilter(koTestInput.fCutoffFrequencyHz_, koTestInput.fSamplingFrequencyHz_), "");
}

INSTANTIATE_TEST_SUITE_P(
  CButterworthLowPassFilter2,
  CButterworthLowPassFilter2ConstructorDeathTest,
  ::testing::Values(
    SConstructorDeathTestInput{ std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::quiet_NaN() },
    SConstructorDeathTestInput{ std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity() },
    SConstructorDeathTestInput{ 10.0F, std::numeric_limits<float>::quiet_NaN() },
    SConstructorDeathTestInput{ std::numeric_limits<float>::quiet_NaN(), 20.0F },
    SConstructorDeathTestInput{ 15.0F, std::numeric_limits<float>::infinity() },
    SConstructorDeathTestInput{ std::numeric_limits<float>::infinity(), 25.0F },
    SConstructorDeathTestInput{ 0.0F, 201.2F },
    SConstructorDeathTestInput{ -0.001F, 50.0F },
    SConstructorDeathTestInput{ -25.88F, 99.44F },
    SConstructorDeathTestInput{ 2.0F, 0.0F },
    SConstructorDeathTestInput{ 3.5F, -0.0001F },
    SConstructorDeathTestInput{ 4.2F, -100.0F },
    SConstructorDeathTestInput{ 33.31F, 66.6F },
    SConstructorDeathTestInput{ 55.5F, 20.0F },
    SConstructorDeathTestInput{ 405.0F, 802.1F }
  ));


