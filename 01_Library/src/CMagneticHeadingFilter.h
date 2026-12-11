/// @file CMagneticHeadingFilter.h
/// @brief Declaration of the magnetic heading filter class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_MAGNETIC_HEADING_FILTER_H
#define C_MAGNETIC_HEADING_FILTER_H

#include "MagneticHeadingFilterApi.h"
#include "MeasurementStructs.h"

/// @brief The class implements estimation of magnetic heading.
class CMagneticHeadingFilter
{
public:
  /// @brief Constructs magnetic heading filter.
  /// @param eMagnetometerId ID of magnetometer sensor to receive inputs from.
  explicit CMagneticHeadingFilter(NFusionLibCommon::ESensorId eMagnetometerId);
  ~CMagneticHeadingFilter() = default;

  /// @brief Pass new attitude parameters to the filter.
  /// Provided inputs must be valid. Validity checks shall be performed by the caller.
  /// @param uAttitudeTimeUs Timestamp of attitude data, [us]
  /// @param fRoll Roll angle, [rad].
  /// @param fPitch Pitch angle, [rad].
  void SetInput(uint64_t uAttitudeTimeUs, float fRoll, float fPitch);

  /// @brief Makes a snapshot of inputs.
  /// Shall be called in a critical section before CMagneticHeadingFilter::Step().
  void PrepareInputs();

  /// @brief The routine implements estimation of magnetic heading.
  /// @param uCurrentTimeUs_ Current time in microseconds.
  /// @param korMagnetometerData Magnetometer measurement.
  void Step(uint64_t uCurrentTimeUs_,
            const NFusionLibCommon::SMagnetometerData& korMagnetometerData);

  /// @brief Retrieve output data.
  /// @return Output data.
  NMagneticHeadingFilterApi::SOutputData GetOutput();

  /// @brief Reset the filter to initial state.
  void Reset();

protected:

private:
  /// @brief The struct to store attitude inputs.
  struct SAttitudeData
  {
    uint64_t uAttitudeTimeUs_ { 0U }; ///< Timestamp, [us]
    float fRoll_ { 0.0F }; ///< Roll angle, [rad]
    float fPitch_ { 0.0F }; ///< Pitch angle, [rad]
    bool bValid_ { false }; ///< True -- valid, false -- invalid
  };

  static constexpr uint64_t skuMaxInputAgeUs_ { 200000U }; ///< Maximum tolerable age of inputs

  const NFusionLibCommon::ESensorId keMagnetometerId_; ///< ID of the magnetometer sensor
  SAttitudeData oAttitudeTmp_; ///< Attitude data storage that gets updated by the setter
  SAttitudeData oAttitude_; ///< Attitude data snapshot used in the estimation algorithm
  static constexpr float skfAlpha_{ 0.1666666F }; ///< Smooting parameter of the low-pass filter, cutoff 2Hz, sampling 10Hz
  float fFilteredHeading_{ 0.0F }; ///< Latest filtered magnetic heading
  bool bIsFilterInitialized_{ false }; ///< Filter status flag: true -- initialized, false otherwise
  NMagneticHeadingFilterApi::SOutputData oOutput_; ///< Output data

#ifdef GOOGLETEST_INCLUDE_GTEST_GTEST_H_
  FRIEND_TEST(CMagneticHeadingFilter, SetAttitudeData);
  FRIEND_TEST(CMagneticHeadingFilter, PrepareInputs);
  FRIEND_TEST(CMagneticHeadingFilter, GetOutput);
  FRIEND_TEST(CMagneticHeadingFilter, Reset);
  FRIEND_TEST(CMagneticHeadingFilterStepTest, StepAttitudeInputTooOld);
  FRIEND_TEST(CMagneticHeadingFilterStepTest, StepMagnetometerDataTooOld);
#endif // GOOGLETEST_INCLUDE_GTEST_GTEST_H_
};

#endif // C_MAGNETIC_HEADING_FILTER_H
