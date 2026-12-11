/// @file CAttitudeMonitor.h
/// @brief Declaration of the monitor class for attitude output.
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_ATTITUDE_MONITOR_API_H
#define C_ATTITUDE_MONITOR_API_H

#include "TSensorMonitor.h"
#include "TMonitorPolicyBase.h"
#include "AttitudeMonitorApi.h"
#include "CMathConstants.h"

#ifdef _MSC_VER
#include "CCsvWriter.h"
#endif // _MSC_VER

class CAttitudeMonitorPolicy : public TMonitorPolicyBase<CAttitudeMonitorPolicy,
                                                         NFusionLibCommon::SAttitudeOutputData,
                                                         NFusionLibCommon::ESensorId::eBahrsFilter1,
                                                         NFusionLibCommon::ESensorId::eBahrsFilter2,
                                                         NFusionLibCommon::ESensorId::eBahrsFilter3,
                                                         NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals,
                                                         100U>
{
  friend struct TMonitorPolicyBase<CAttitudeMonitorPolicy,
                                   NFusionLibCommon::SAttitudeOutputData,
                                   NFusionLibCommon::ESensorId::eBahrsFilter1,
                                   NFusionLibCommon::ESensorId::eBahrsFilter2,
                                   NFusionLibCommon::ESensorId::eBahrsFilter3,
                                   NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals,
                                   100U>;

  static float getScalarSignalByLabelImpl(const NFusionLibCommon::SAttitudeOutputData& orSensorData,
    NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType eSignalLabel);

  static float getSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor, NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType eSignalLabel, const CMeasurement& korMeasurement);

  static float getFilteredSignalVarianceImpl(NFusionLibCommon::ESensorId eSensor, NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType eSignalLabel, const CScalarSignals& korFilteredSignals);

  static CParityMonitor::SParameters getParityMonitorParametersImpl(NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType eSignalLabel);
};


class CAttitudeMonitor : public TSensorMonitor<CAttitudeMonitorPolicy>
{
protected:
  /// Pitch threshold for switching from aerospace Euler angles to Euler angles 3-1-2.
  static constexpr float skfPitchThreshold_{ 70.0F * NNavigationUtilities::CMathConstants::skfDegToRad_ };

  /// @brief Preprocess redundant attitude data to ensure proper handling of angle roll-overs and singularity.
  ///
  /// ## Function design
  /// 
  /// ### Zero or one valid input measurement
  /// The function SHALL return the input data unchanged.
  /// 
  /// ### Two or three valid input measurements
  /// -# The function SHALL convert input Euler angles to Euler angles 3-1-2 if all pitch measurements are in the neighborhood
  ///    of the pitch singularity defined by the threshold @ref CAttitudeMonitor::skfPitchThreshold_.
  /// -# IF the angles are converted to Euler angles 3-1-2, THEN the function SHALL adjust converted pitch angles to
  ///    handle gracefully range roll-overs.
  /// -# IF the angles are NOT converted to Euler angles 3-1-2, THEN the function SHALL adjust original roll angles to
  ///    to handle gracefully range roll-overs.
  /// -# The function SHALL return the input data with adjusted angles.
  RedundantInputData preprocessInputData(const RedundantInputData& korMeasurements) const final;

  friend class CAttitudeMonitorTest;
};

#ifdef _MSC_VER

class CAttitudeMonitorWithDebugOutput : public CAttitudeMonitor
{
public:
  CAttitudeMonitorWithDebugOutput();

  void WriteDebugOutput();

private:
  class CAttitudeMonitorDebugWriter : public CCsvWriter
  {
  public:
    CAttitudeMonitorDebugWriter() = delete;
    CAttitudeMonitorDebugWriter(const string& korFilename);

    void Write(STmpMonitorData& oTmpMonitorData,
      CParityMonitorArray& orParityMonitorArray);

  protected:

  private:
    static const vector<string> koColumnNames_;
  };

  CAttitudeMonitorDebugWriter oDebugWriter_;
};

#endif // _MSC_VER

#endif // C_ATTITUDE_MONITOR_API_H

