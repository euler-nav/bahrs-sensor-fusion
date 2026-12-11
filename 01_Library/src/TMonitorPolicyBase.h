/// @file TMonitorPolicyBase.h
/// @brief Implementation of a base class for sensor monitor policy classes.
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef T_MONITOR_POLICY_BASE_H
#define T_MONITOR_POLICY_BASE_H

#include "CommonMonitorTypes.h"
#include "CParityMonitor.h"

/// @brief A base class for implementing sensor monitor policy classes.
/// Classes derived from this base shall be used to instantiate the sensor monitor template.
/// @tparam Derived Derived class (we use CRTP)
/// @tparam SensorDataType A type that store sensor readings. Must be derived from NFusionLibCommon::SMeasurementBase.
/// @tparam LabeledArrayStruct Signal labels for monitor output data. The type must be created with the macro DECLARE_LABELED_ARRAY_TEMPLATE().
/// @tparam SensorId1 ID of the first sensor.
/// @tparam SensorId2 ID of the second sensor.
/// @tparam SensorId3 ID of the third sensor.
/// @tparam SignalSamplingFrequency Signal sampling frequency.
template<class Derived,
         class SensorDataType,
         NFusionLibCommon::ESensorId SensorId1,
         NFusionLibCommon::ESensorId SensorId2,
         NFusionLibCommon::ESensorId SensorId3,
         class LabeledArrayStruct,
         uint16_t SignalSamplingFrequency>
struct TMonitorPolicyBase
{
  static_assert(std::is_base_of_v<NFusionLibCommon::SMeasurementBase, SensorDataType>, "Template parameter class SensorDataType must be derived from NFusionLibCommon::SMeasurementBase.");

  using CRedundantInputData = NMonitorTypes::TRedundantSensorData<SensorDataType, SensorId1, SensorId2, SensorId3>; ///< Input data type of the redundancy-based sensor monitor.
  using COutputData = NMonitorTypes::TMultidimensionalSignal<LabeledArrayStruct>; ///< Output data type of the redundancy-based sensor monitor.
  using EScalarSignalLabels = typename LabeledArrayStruct::EnumType; ///< Enum type for signal labels.
  using CScalarSignals = typename LabeledArrayStruct::template TLabeledArray<float>; ///< An array of scalar signals.
  using CMeasurement = typename CRedundantInputData::DataType;

  static constexpr float skfSignalSamplingFreq_{ static_cast<float>(SignalSamplingFrequency) }; ///< Sensor sampling frequency
  static constexpr NFusionLibCommon::ESensorId skeSensorId1_{ SensorId1 }; ///< ID of the first redundant sensor
  static constexpr NFusionLibCommon::ESensorId skeSensorId2_{ SensorId2 }; ///< ID of the second redundant sensor
  static constexpr NFusionLibCommon::ESensorId skeSensorId3_{ SensorId3 }; ///< ID of the third redundant sensor

  /// @brief Get scalar sensor signal from a data type by signal label.
  /// Sensor measurements can be stored in arbitrary objects. The function shall extract a single scalar component
  /// of a multidimentional sensor readings stored as SensorDataType.
  /// @param orSensorData Sensor readings.
  /// @param eSignalLabel Signal to extract.
  /// @return Signal value.
  static float GetScalarSignalByLabel(const SensorDataType& orSensorData, typename LabeledArrayStruct::EnumType eSignalLabel)
  {
    return Derived::getScalarSignalByLabelImpl(orSensorData, eSignalLabel);
  }

  /// @brief Get parity monitor parameters.
  /// @param eSignalLabel Signal label.
  /// @return Parameters of the parity monitor for the given signal.
  static CParityMonitor::SParameters GetParityMonitorParameters(typename LabeledArrayStruct::EnumType eSignalLabel)
  {
    return Derived::getParityMonitorParametersImpl(eSignalLabel);
  }

  static float GetSignalVariance(NFusionLibCommon::ESensorId eSensor, EScalarSignalLabels eSignalLabel, const CMeasurement& korMeasurement)
  {
    return Derived::getSignalVarianceImpl(eSensor, eSignalLabel, korMeasurement);
  }

  static float GetFilteredSignalVariance(NFusionLibCommon::ESensorId eSensor, EScalarSignalLabels eSignalLabel, const CScalarSignals& korFilteredSignals)
  {
    return Derived::getFilteredSignalVarianceImpl(eSensor, eSignalLabel, korFilteredSignals);
  }
};

#endif // T_MONITOR_POLICY_BASE_H
