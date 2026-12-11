/// @file CParityMonitor.h
/// @brief Declaration of the parity monitor class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_PARITY_MONITOR_H
#define C_PARITY_MONITOR_H

#include "Eigen/Dense"
#include "CLowpassFilter.h"
#include "CommonMonitorTypes.h"

class CParityMonitor
{
public:
#ifdef UNIT_TESTS
  friend class CParityMonitorAccessor;
#endif // UNIT_TESTS

  struct SParameters
  {
    float fDecisionThreshold2_ { 0.0F };
    float fDecisionThresholdLowpass2_ { 0.0F };
    float fDecisionThreshold3_ { 0.0F };
    float fDecisionThresholdLowpass3_ { 0.0F };
    float fLowpassFilterCutoffFreq_ { 1.0F };
    float fSignalSamplingFreq_ { 1.0F };
  };

  struct SParityVectorOffsets
  {
    Eigen::Vector2f oNominal_ { 0.0F, 0.0F };
    float afWithExclusion_[3] { 0.0F, 0.0F, 0.0F };
  };

  CParityMonitor() = default;

  CParityMonitor(const SParameters& korParams);

  NMonitorTypes::EDetectionResult DetectFailures(const Eigen::Vector3f& korSignals,
                                                 const Eigen::Vector3f& korVariances,
                                                 const Eigen::Vector3f& korFilteredSignals,
                                                 const Eigen::Vector3f& korVariancesForFilteredSignals,
                                                 int iSignalCount);

  NMonitorTypes::EIsolationResult FindFaultySensor(const Eigen::Vector3f& korSignals,
                                                   const Eigen::Vector3f& korVariances,
                                                   const Eigen::Vector3f& korFilteredSignals,
                                                   const Eigen::Vector3f& korVariancesForFilteredSignals,
                                                   int iSignalCount,
                                                   int& irFailedSensorIndex);

  float GetLatestDecisionVariable();

  float GetLatestDecisionVariableFilteredSignal();

  static Eigen::Vector2f ParityVector(const Eigen::Vector3f& korSignals, int iSignalCount);

  static Eigen::Matrix<float, 2, 3> GetParityMatrix(int iSignalCount);

protected:

private:

  struct SFailureDetectionResult
  {
    NMonitorTypes::EDetectionResult eDetectionResult_{ NMonitorTypes::EDetectionResult::eInvalid };
    float fDecisionVariable_{ 0.0F };
    float fDecisionVariableFilteredSignal_{ 0.0F };
  };

  static SFailureDetectionResult detectFailuresInternal(const Eigen::Vector3f& korSignals,
                                                        const Eigen::Vector3f& korVariances,
                                                        const Eigen::Vector3f& korFilteredSignals,
                                                        const Eigen::Vector3f& korVariancesForFilteredSignals,
                                                        const SParameters& korParams,
                                                        int iSignalCount);

  static float computeDecisionVariable(const Eigen::Vector3f& korSignals,
                                       const Eigen::Vector3f& korVariances,
                                       int iSignalCount);

  static float getDecisionThreshold(const SParameters& korParams, int iSignalCount);

  static float getLowpassDecisionThreshold(const SParameters& korParams, int iSignalCount);

  SParameters oParams_;
  float fLatestDecisionVariable_ { 0.0F };
  float fLatestDecisionVariableFilteredSignal_{ 0.0F };

};

#endif // C_PARITY_MONITOR_H
