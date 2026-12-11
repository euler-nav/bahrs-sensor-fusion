/// @file TSensorMonitor.h
/// @brief Implementation of a sensor monitor template.
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef T_SENSOR_MONITOR_H
#define T_SENSOR_MONITOR_H

#include "CParityMonitor.h"
#include "CommonMonitorTypes.h"
#include "NavigationUtilities.h"

/// @brief A sensor monitor class template.
/// @tparam MonitorPolicy Monitor policy class. Must instantiate and inherit from TMonitorPolicyBase.
template <class MonitorPolicy>
class TSensorMonitor
{
public:
  using RedundantInputData = typename MonitorPolicy::CRedundantInputData;
  using OutputData = typename MonitorPolicy::COutputData;
  using CParityMonitorArray = typename OutputData::SLabeledArrayStruct::template TLabeledArray<CParityMonitor>;
  using CMonitorPolicy = MonitorPolicy;

  TSensorMonitor();
  ~TSensorMonitor() = default;

  /// @brief Get state of the monitor
  /// @return Monitor state
  NMonitorTypes::EMonitorState GetState()
  {
    return NMonitorTypes::EMonitorState::eRunning;
  }

  /// @brief Execute redundancy-based fault detection and isolation.
  ///
  /// ## Function design
  ///
  /// ### Initialization
  ///
  /// -# The function SHALL estimate offsets of parity vectors using valid triple-redundant sensor measurements
  ///    accumulaated during 1 second of operation.
  /// -# The monitor state SHALL be "initializing" during initialization.
  /// -# When initialization is completed, the monitor SHALL change state to "running".
  /// -# The monitor SHALL mark output "invalid" during initialization.
  ///
  /// ### Running state: no valid input
  ///
  /// IF there is not valid input data, THEN the monitor SHALL mark all output signals invalid.
  ///
  /// ### Running state: one valid input
  ///
  /// -# IF there is one valid input, THEN the monitor SHALL provide the received input to the output interface.
  /// -# The monitor SHALL report that fault detection is unavailable.
  /// -# Fault isolation status SHALL be set to "invalid".
  /// -# Isolated sensor ID SHALL be set to "unknown".
  ///
  /// ### Running state: two valid inputs
  ///
  /// -# IF there are 2 valid inputs, THEN the monitor SHALL execute fault detection.
  /// -# The monitor SHALL report the outcome of the fault detection.
  /// -# WHEN there are no failures, the monitor SHALL provide data of the sensor that has got higher priority.
  /// -# WHEN there are no failures, the fault isolation status SHALL be "invalid".
  /// -# IF a failure is detected, THEN the monitor SHALL provide an average value of redundant signals.
  /// -# IF a failure is detected, THEN the fault isolation status SHALL be "unavailable".
  /// -# Isolated sensor ID SHALL be set to "unknown".
  /// -# IF the monitor provides an average value of redundant signals, THEN the signal timestamp SHALL be an
  ///    average of single signal timestamps.
  /// -# IF the the monitor provides an average value of redundant signals, THEN the provided sensor ID SHALL be "unknown".
  ///
  /// ### Running state: three valid inputs
  ///
  /// -# If there are 3 valid inputs, THEN the monitor SHALL execute fault detection.
  /// -# The monitor SHALL report the outcome of the fault detection.
  /// -# WHEN there are no failures, the monitor SHALL provide data of the sensor that has got higher priority.
  /// -# WHEN there are no failures, the faul isolation status SHALL be "invalid".
  /// -# IF a failure is detected, THEN the monitor SHALL execute fault isolation.
  /// -# The monitor SHALL report the outcome of the fault isolation.
  /// -# WHEN fault isolation result is "success", isolated sensor ID SHALL be set to ID of the failed sensor.
  /// -# IF fault isolation fails, THEN isolated sensor ID SHALL be set to "unknown".
  /// -# WHEN faulty sensor is successfully isolated, the monitor SHALL provide data of the correctly operating
  ///    sensor that has got higher priority.
  /// -# IF fault isolation fails, THEN the monitor SHALL provide an average value of redundant signals.
  /// -# IF the monitor provides an average value of redundant signals, THEN the signal timestamp SHALL be an
  ///    average of single signal timestamps.
  /// -# IF the the monitor provides an average value of redundant signals, THEN the provided sensor ID SHALL be "unknown".
  ///
  /// @param korMeasurements Redundant measurement inputs.
  /// @return Output data.
  OutputData RedundancyMonitor(const RedundantInputData& korMeasurements);

protected:

  using EScalarSignals = typename MonitorPolicy::EScalarSignalLabels;
  using ERedundantSensorLabels = typename RedundantInputData::ERedundantSensorLabels;
  using CDetectionResults = typename OutputData::SLabeledArrayStruct::template TLabeledArray<NMonitorTypes::EDetectionResult>;
  using CIsolationResults = typename OutputData::SLabeledArrayStruct::template TLabeledArray<NMonitorTypes::EIsolationResult>;
  using CFaultySensorIndices = typename OutputData::SLabeledArrayStruct::template TLabeledArray<int>;
  using CRedundantSignalArray = typename OutputData::SLabeledArrayStruct::template TLabeledArray<Eigen::Vector3f>;
  using CRedundantSignalFilters = NMonitorTypes::SRedundantSensorDataArrayTemplate::TLabeledArray<CLowpassFilter>;
  using CRedundantFilterArray = typename OutputData::SLabeledArrayStruct::template TLabeledArray<CRedundantSignalFilters>;
  using CRedundantMeasurementTimestampsUs = NMonitorTypes::SRedundantSensorDataArrayTemplate::TLabeledArray<uint64_t>;

  /// @brief Auxiliary data that needs to be reset every epoch.
  struct STmpMonitorData
  {
    CDetectionResults oDetectionResults_{ NMonitorTypes::EDetectionResult::eInvalid }; ///< Result of fault detection step
    CIsolationResults oIsolationResults_{ NMonitorTypes::EIsolationResult::eInvalid }; ///< Result of fault isolation step
    CFaultySensorIndices oFaultySensorIndices_{ -1 }; ///< Index of the faulty sensor
    int iMeasurementCount_{ 0 }; ///< Current number of redundant measurements
  };

  /// @brief Preprocess input data.
  /// 
  /// The default implementation forwards the input data unchanged. Primarily used for
  /// handling special cases like attitude data that may need to be adjusted do to singularity
  /// of Euler angles and general angle range roll-overs.
  /// 
  /// @param korMeasurements Redundant measurement inputs.
  /// @return Preprocessed input data.
  virtual RedundantInputData preprocessInputData(const RedundantInputData& korMeasurements) const
  {
    return korMeasurements;
  }

  /// @brief Prepares redundant sensor signals for fault detection.
  ///
  /// This function iterates through all valid redundant measurements and:
  ///   - Extracts scalar signals (via MonitorPolicy::GetScalarSignalByLabel).
  ///   - Computes the total variance for each signal based on scale factor errors, biases, and sensor noise.
  ///   - Stores the signal and its variance in the internal arrays for the parity monitors.
  ///   - Computes the number of valid measurements.
  ///
  /// @param korMeasurements Input redundant measurements.
  void prepareSignalsForParityMonitor(const RedundantInputData& korMeasurements);

  /// @brief Prepare an output object.
  /// @param korMeasurements Redundant measurement inputs.
  /// @param orOutputData Output data object to be filled.
  void prepareOutput(const RedundantInputData& korMeasurements, OutputData& orOutputData);

  CParityMonitorArray oScalarParityMonitors_; ///< Array of parity monitors (one per scalar signal).
  STmpMonitorData oTmpMonitorData_;
  CRedundantFilterArray oRedundantFilterArray_; ///< Lowpass filters for every redundant scalar signal.
  CRedundantSignalArray oRedundantSignals_; ///< Internal storage for redundant measurements.
  CRedundantSignalArray oRedundantFilteredSignals_; ///< Internal storage for redundant filtered measurements.
  CRedundantSignalArray oVariances_; ///< Variances of the redundant measurements.
  CRedundantSignalArray oVariancesForFilteredSignals_; ///< Variances of the redundant filtered measurements.
  CRedundantMeasurementTimestampsUs oPreviousMeasurementTimestampsUs_{ 0U }; ///< Timestamps of the previous measurements.
  const typename OutputData::SLabeledArrayStruct::CSensorLabels koSignalLabels_{ OutputData::SLabeledArrayStruct::GetSensorLabels() };
  const NMonitorTypes::SRedundantSensorDataArrayTemplate::CSensorLabels koRedundantSensorLabels_{ NMonitorTypes::SRedundantSensorDataArrayTemplate::GetSensorLabels() }; ///< An array of labels to loop through.

#ifdef GOOGLETEST_INCLUDE_GTEST_GTEST_H_
  FRIEND_TEST(CBarometerMonitorTest, GetState);
  FRIEND_TEST(CImuMonitorTest, GetState);
  FRIEND_TEST(CAttitudeMonitorTest, GetState);
  FRIEND_TEST(CVerticalChannelMonitorTest, GetState);
#endif // GOOGLETEST_INCLUDE_GTEST_GTEST_H_
};

template <class MonitorPolicy>
TSensorMonitor<MonitorPolicy>::TSensorMonitor()
{
  for (EScalarSignals eSignalLabel : koSignalLabels_)
  {
    const auto koParameters = MonitorPolicy::GetParityMonitorParameters(eSignalLabel);
    oScalarParityMonitors_[eSignalLabel] = CParityMonitor(koParameters);

    for (ERedundantSensorLabels eSensorLabel : koRedundantSensorLabels_)
    {
      oRedundantFilterArray_[eSignalLabel][eSensorLabel].Reset();
      oRedundantFilterArray_[eSignalLabel][eSensorLabel].Configure(koParameters.fLowpassFilterCutoffFreq_, koParameters.fSignalSamplingFreq_);
    }
  }
}

template <class MonitorPolicy>
typename TSensorMonitor<MonitorPolicy>::OutputData TSensorMonitor<MonitorPolicy>::RedundancyMonitor(const RedundantInputData& korMeasurements)
{
  OutputData oOutput;

  oTmpMonitorData_ = STmpMonitorData();

  CDetectionResults& orDetectionResults = oTmpMonitorData_.oDetectionResults_;
  CIsolationResults& orIsolationResults = oTmpMonitorData_.oIsolationResults_;
  CFaultySensorIndices& orFaultySensorIndices = oTmpMonitorData_.oFaultySensorIndices_;
  int& irMeasurementCount = oTmpMonitorData_.iMeasurementCount_;

  const auto koMeasurements = preprocessInputData(korMeasurements);

  prepareSignalsForParityMonitor(koMeasurements);

  for (EScalarSignals eLabel : koSignalLabels_)
  {
    orDetectionResults[eLabel] = oScalarParityMonitors_[eLabel].DetectFailures(oRedundantSignals_[eLabel],
      oVariances_[eLabel],
      oRedundantFilteredSignals_[eLabel],
      oVariancesForFilteredSignals_[eLabel],
      irMeasurementCount);

    if (NMonitorTypes::EDetectionResult::eFailure == orDetectionResults[eLabel])
    {
      orIsolationResults[eLabel] = oScalarParityMonitors_[eLabel].FindFaultySensor(oRedundantSignals_[eLabel],
        oVariances_[eLabel],
        oRedundantFilteredSignals_[eLabel],
        oVariancesForFilteredSignals_[eLabel],
        irMeasurementCount,
        orFaultySensorIndices[eLabel]);
    }
  }

  prepareOutput(koMeasurements, oOutput);

  return oOutput;
}

template <class MonitorPolicy>
void TSensorMonitor<MonitorPolicy>::prepareSignalsForParityMonitor(const RedundantInputData& korMeasurements)
{
  int& irMeasurementCount = oTmpMonitorData_.iMeasurementCount_;

  for (ERedundantSensorLabels eSensorLabel : koRedundantSensorLabels_)
  {
    const typename RedundantInputData::DataType koMeasurement = korMeasurements.Get(eSensorLabel);

    if (true == koMeasurement.bValid_)
    {
      // Apply low-pass filtering to all the signals and collect results
      typename MonitorPolicy::CScalarSignals oSignals{};
      typename MonitorPolicy::CScalarSignals oFilteredSignals{};
      const int32_t kiTimeDiffUs = NNavigationUtilities::DiffOfUnsigned<uint64_t>(koMeasurement.uTimestampUs_, oPreviousMeasurementTimestampsUs_[eSensorLabel]);
      const bool bNeedToResetFilter{ kiTimeDiffUs < 0 || kiTimeDiffUs > 1'000'000 };

      oPreviousMeasurementTimestampsUs_[eSensorLabel] = koMeasurement.uTimestampUs_;

      for (EScalarSignals eSignalLabel : koSignalLabels_)
      {
        oSignals[eSignalLabel] = MonitorPolicy::GetScalarSignalByLabel(koMeasurement, eSignalLabel);

        if (bNeedToResetFilter)
        {
          oRedundantFilterArray_[eSignalLabel][eSensorLabel].Reset();
        }

        oRedundantFilterArray_[eSignalLabel][eSensorLabel].Add(oSignals[eSignalLabel]); // Update the low-pass filter
        oFilteredSignals[eSignalLabel] = oRedundantFilterArray_[eSignalLabel][eSensorLabel].Get();
      }

      // Collect inputs for the parity monitor
      for (EScalarSignals eSignalLabel : koSignalLabels_)
      {
        
        oRedundantSignals_[eSignalLabel](irMeasurementCount) = oSignals[eSignalLabel];
        oRedundantFilteredSignals_[eSignalLabel](irMeasurementCount) = oFilteredSignals[eSignalLabel];
        oVariances_[eSignalLabel](irMeasurementCount) = MonitorPolicy::GetSignalVariance(koMeasurement.eSensorId_, eSignalLabel, koMeasurement);
        oVariancesForFilteredSignals_[eSignalLabel](irMeasurementCount) = MonitorPolicy::GetFilteredSignalVariance(koMeasurement.eSensorId_, eSignalLabel, oFilteredSignals);
      }

      ++irMeasurementCount;
    }
  }
}

template <class MonitorPolicy>
void TSensorMonitor<MonitorPolicy>::prepareOutput(const RedundantInputData& korMeasurements, OutputData& orOutputData)
{
  CFaultySensorIndices& orFaultySensorIndices = oTmpMonitorData_.oFaultySensorIndices_;
  CDetectionResults& orDetectionResults = oTmpMonitorData_.oDetectionResults_;
  CIsolationResults& orIsolationResults = oTmpMonitorData_.oIsolationResults_;

  orOutputData = OutputData();

  for (EScalarSignals eSignal : koSignalLabels_)
  {
    if ((orDetectionResults[eSignal] == NMonitorTypes::EDetectionResult::eGood) ||
        (orDetectionResults[eSignal] == NMonitorTypes::EDetectionResult::eUnavailable) ||
        ((orDetectionResults[eSignal] == NMonitorTypes::EDetectionResult::eFailure) && (orIsolationResults[eSignal] == NMonitorTypes::EIsolationResult::eGood)))
    {
      int32_t iMeasurement = 0;

      for (ERedundantSensorLabels eSensor : koRedundantSensorLabels_)
      {
        typename RedundantInputData::DataType oMeasurement = korMeasurements.Get(eSensor);

        if (oMeasurement.bValid_)
        {
          if (iMeasurement != orFaultySensorIndices[eSignal])
          {
            orOutputData.GetSignal(eSignal).fSignal_ = MonitorPolicy::GetScalarSignalByLabel(oMeasurement, eSignal);
            orOutputData.GetSignal(eSignal).uTimestampUs_ = oMeasurement.uTimestampUs_;
            orOutputData.GetSignal(eSignal).eSensorId_ = oMeasurement.eSensorId_;
            orOutputData.GetSignal(eSignal).eDetectionResults_ = oTmpMonitorData_.oDetectionResults_[eSignal];
            orOutputData.GetSignal(eSignal).eIsolationResults_ = oTmpMonitorData_.oIsolationResults_[eSignal];

            if (orFaultySensorIndices[eSignal] > -1)
            {
              assert((orFaultySensorIndices[eSignal] >= 0) && \
                (orFaultySensorIndices[eSignal] < static_cast<int>(ERedundantSensorLabels::eCount)));

              ERedundantSensorLabels eFailedSensor = static_cast<ERedundantSensorLabels>(orFaultySensorIndices[eSignal]);
              orOutputData.GetSignal(eSignal).eIsolatedSensor_ = korMeasurements.Get(eFailedSensor).eSensorId_;
            }

            orOutputData.GetSignal(eSignal).bValid_ = true;
            break;
          }

          ++iMeasurement;
        }
      }
    }
    else if (orDetectionResults[eSignal] == NMonitorTypes::EDetectionResult::eFailure)
    {
      // Isolation is either unavailable or failed

      for (ERedundantSensorLabels eLabel : koRedundantSensorLabels_)
      {
        typename RedundantInputData::DataType oMeasurement = korMeasurements.Get(eLabel);

        if (oMeasurement.bValid_)
        {
          orOutputData.GetSignal(eSignal).fSignal_ += MonitorPolicy::GetScalarSignalByLabel(oMeasurement, eSignal);
          orOutputData.GetSignal(eSignal).uTimestampUs_ += oMeasurement.uTimestampUs_;
        }
      }

      if (oTmpMonitorData_.iMeasurementCount_ > 0)
      {
        orOutputData.GetSignal(eSignal).fSignal_ /= static_cast<float>(oTmpMonitorData_.iMeasurementCount_);
        orOutputData.GetSignal(eSignal).uTimestampUs_ /= oTmpMonitorData_.iMeasurementCount_;
      }
      else
      {
        assert(false);
      }

      orOutputData.GetSignal(eSignal).eDetectionResults_ = oTmpMonitorData_.oDetectionResults_[eSignal];
      orOutputData.GetSignal(eSignal).eIsolationResults_ = oTmpMonitorData_.oIsolationResults_[eSignal];
      orOutputData.GetSignal(eSignal).eSensorId_ = NFusionLibCommon::ESensorId::eUnknown;
      orOutputData.GetSignal(eSignal).bValid_ = true;
    }
  }
}

#endif // T_SENSOR_MONITOR_H
