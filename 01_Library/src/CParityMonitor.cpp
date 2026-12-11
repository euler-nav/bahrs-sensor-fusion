/// @file CParityMonitor.cpp
/// @brief Implementation of the parity monitor class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CParityMonitor.h"

static constexpr float kafParityMatrix2[1][2] = { 0.70710678F, -0.70710678F };
static constexpr float kafParityMatrix3[2][3] = { { 0.70710678F, -0.70710678F, 0.0F },
                                                  { 0.4082482F, 0.4082482F, -0.8164965F } };

static const float* getParityMatrixPointer(int iSignalCount);

CParityMonitor::CParityMonitor(const SParameters& korParams) :
  oParams_(korParams)
{
}

NMonitorTypes::EDetectionResult CParityMonitor::DetectFailures(const Eigen::Vector3f& korSignals,
                                                               const Eigen::Vector3f& korVariances,
                                                               const Eigen::Vector3f& korFilteredSignals,
                                                               const Eigen::Vector3f& korVariancesForFilteredSignals,
                                                               int iSignalCount)
{
  const auto koDetectionResult = detectFailuresInternal(korSignals, korVariances, korFilteredSignals, korVariancesForFilteredSignals, oParams_, iSignalCount);

  fLatestDecisionVariable_ = koDetectionResult.fDecisionVariable_;
  fLatestDecisionVariableFilteredSignal_ = koDetectionResult.fDecisionVariableFilteredSignal_;

  return koDetectionResult.eDetectionResult_;
}

NMonitorTypes::EIsolationResult CParityMonitor::FindFaultySensor(const Eigen::Vector3f& korSignals,
                                                                 const Eigen::Vector3f& korVariances,
                                                                 const Eigen::Vector3f& korFilteredSignals,
                                                                 const Eigen::Vector3f& korVariancesForFilteredSignals,
                                                                 int iSignalCount,
                                                                 int& irFailedSensorIndex)
{
  NMonitorTypes::EIsolationResult eResult{ NMonitorTypes::EIsolationResult::eFailed };

  if (3 == iSignalCount)
  {
    // Identify the faulty sensor
    for (int iSensorToExclude = 0; iSensorToExclude < iSignalCount; ++iSensorToExclude)
    {
      Eigen::Vector3f oSignalsTmp, oVariancesTmp, oFilteredSignalsTmp, oVariancesForFilteredSignalsTmp;
      int iNextIndexToAdd = 0;

      for (int iIndex = 0; iIndex < iSignalCount; ++iIndex)
      {
        if (iIndex != iSensorToExclude)
        {
          oSignalsTmp(iNextIndexToAdd) = korSignals(iIndex);
          oVariancesTmp(iNextIndexToAdd) = korVariances(iIndex);
          oFilteredSignalsTmp(iNextIndexToAdd) = korFilteredSignals(iIndex);
          oVariancesForFilteredSignalsTmp(iNextIndexToAdd) = korVariancesForFilteredSignals(iIndex);
          ++iNextIndexToAdd;
        }
      }

      const auto koDetectionResult = detectFailuresInternal(oSignalsTmp, oVariancesTmp, oFilteredSignalsTmp, oVariancesForFilteredSignalsTmp, oParams_, 2);

      if (NMonitorTypes::EDetectionResult::eGood == koDetectionResult.eDetectionResult_)
      {
        irFailedSensorIndex = iSensorToExclude;
        eResult = NMonitorTypes::EIsolationResult::eGood;
        break;
      }
    }
  }
  else if ((2 == iSignalCount) || (1 == iSignalCount))
  {
    eResult = NMonitorTypes::EIsolationResult::eUnavailable;
  }
  else
  {
    eResult = NMonitorTypes::EIsolationResult::eInvalid;
  }

  return eResult;
}

float CParityMonitor::GetLatestDecisionVariable()
{
  return fLatestDecisionVariable_;;
}

float CParityMonitor::GetLatestDecisionVariableFilteredSignal()
{
  return fLatestDecisionVariableFilteredSignal_;
}

Eigen::Vector2f CParityMonitor::ParityVector(const Eigen::Vector3f& korSignals, int iSignalCount)
{
  Eigen::Vector2f oParityVector;
  oParityVector.setZero();

  const float* kfpParityMatrix = getParityMatrixPointer(iSignalCount);

  if (2 == iSignalCount)
  {
    oParityVector(0) = kfpParityMatrix[0] * korSignals(0) + kfpParityMatrix[1] * korSignals(1);
  }
  else if (3 == iSignalCount)
  {
    Eigen::Matrix<float, 2, 3> oParityMatrix;

    for (int iRow = 0; iRow < oParityMatrix.rows(); ++iRow)
    {
      for (int iCol = 0; iCol < oParityMatrix.cols(); ++iCol)
      {
        oParityMatrix(iRow, iCol) = kfpParityMatrix[iRow * iSignalCount + iCol];
      }
    }

    oParityVector = oParityMatrix * korSignals;
  }
  else
  {
    // Do nothing
  }

  return oParityVector;
}

Eigen::Matrix<float, 2, 3> CParityMonitor::GetParityMatrix(int iSignalCount)
{
  Eigen::Matrix<float, 2, 3> oParityMatrix;
  const float* kfpParityMatrix = getParityMatrixPointer(iSignalCount);

  oParityMatrix.setZero();

  if (2 == iSignalCount)
  {
    oParityMatrix(0, 0) = kfpParityMatrix[0];
    oParityMatrix(0, 1) = kfpParityMatrix[1];
  }
  else if (3 == iSignalCount)
  { 
    for (int iRow = 0; iRow < oParityMatrix.rows(); ++iRow)
    {
      for (int iCol = 0; iCol < oParityMatrix.cols(); ++iCol)
      {
        oParityMatrix(iRow, iCol) = kfpParityMatrix[iRow * iSignalCount + iCol];
      }
    }
  }
  else
  {
    // Do nothing
  }

  return oParityMatrix;
}

CParityMonitor::SFailureDetectionResult CParityMonitor::detectFailuresInternal(const Eigen::Vector3f& korSignals,
                                                                               const Eigen::Vector3f& korVariances,
                                                                               const Eigen::Vector3f& korFilteredSignals,
                                                                               const Eigen::Vector3f& korVariancesForFilteredSignals,
                                                                               const SParameters& korParams,
                                                                               int iSignalCount)
{
  SFailureDetectionResult oResult{};

  oResult.eDetectionResult_ = NMonitorTypes::EDetectionResult::eInvalid;

  if (iSignalCount == 1)
  {
    oResult.eDetectionResult_ = NMonitorTypes::EDetectionResult::eUnavailable;
  }
  else if ((iSignalCount == 2) || (iSignalCount == 3))
  {
    oResult.fDecisionVariable_ = computeDecisionVariable(korSignals, korVariances, iSignalCount);
    oResult.fDecisionVariableFilteredSignal_ = computeDecisionVariable(korFilteredSignals, korVariancesForFilteredSignals, iSignalCount);

    if (oResult.fDecisionVariable_ > getDecisionThreshold(korParams, iSignalCount))
    {
      oResult.eDetectionResult_ = NMonitorTypes::EDetectionResult::eFailure;
    }
    else if (oResult.fDecisionVariableFilteredSignal_ > getLowpassDecisionThreshold(korParams, iSignalCount))
    {
      oResult.eDetectionResult_ = NMonitorTypes::EDetectionResult::eFailure;
    }
    else
    {
      oResult.eDetectionResult_ = NMonitorTypes::EDetectionResult::eGood;
    }
  }
  else
  {
    oResult.eDetectionResult_ = NMonitorTypes::EDetectionResult::eInvalid;
  }

  return oResult;
}

float CParityMonitor::computeDecisionVariable(const Eigen::Vector3f& korSignals,
                                              const Eigen::Vector3f& korVariances,
                                              int iSignalCount)
{
  float fDecisionVariable = 0.0F;
  const float* kfpParityMatrix = getParityMatrixPointer(iSignalCount);
  Eigen::Vector2f oParityVector = ParityVector(korSignals, iSignalCount);

  if (2 == iSignalCount)
  {
    float fTmp = (kfpParityMatrix[0] * kfpParityMatrix[0]) * korVariances(0) + (kfpParityMatrix[1] * kfpParityMatrix[1]) * korVariances(1);
    fDecisionVariable = (oParityVector(0) * oParityVector(0)) / fTmp;
  }
  else if (3 == iSignalCount)
  {
    Eigen::Matrix<float, 2, 3> oParityMatrix;
    
    for (int iRow = 0; iRow < oParityMatrix.rows(); ++iRow)
    {
      for (int iCol = 0; iCol < oParityMatrix.cols(); ++iCol)
      {
        oParityMatrix(iRow, iCol) = kfpParityMatrix[iRow * iSignalCount + iCol];
      }
    }

    Eigen::Matrix3f oNoiseCovariance;

    oNoiseCovariance.setZero();
    oNoiseCovariance.diagonal() = korVariances;

    Eigen::Matrix2f oParityCovariance = (oParityMatrix * oNoiseCovariance) * oParityMatrix.transpose();

    // Compute Mahalonobis distance.
    fDecisionVariable = ((oParityVector.transpose() * oParityCovariance.inverse()) * oParityVector)(0, 0);
  }
  else
  {
    // We shall never land here.
    assert(false);
  }

  return fDecisionVariable;
}

float CParityMonitor::getDecisionThreshold(const SParameters& korParams, int iSignalCount)
{
  float fThreshold = 0.0F;

  if (2 == iSignalCount)
  {
    fThreshold = korParams.fDecisionThreshold2_;
  }
  else if (3 == iSignalCount)
  {
    fThreshold = korParams.fDecisionThreshold3_;
  }
  else
  {
    assert(false);
  }

  return fThreshold;
}

float CParityMonitor::getLowpassDecisionThreshold(const SParameters& korParams, int iSignalCount)
{
  float fThreshold = 0.0F;

  if (2 == iSignalCount)
  {
    fThreshold = korParams.fDecisionThresholdLowpass2_;
  }
  else if (3 == iSignalCount)
  {
    fThreshold = korParams.fDecisionThresholdLowpass3_;
  }
  else
  {
    assert(false);
  }

  return fThreshold;
}

static const float* getParityMatrixPointer(int iSignalCount)
{
  const float* kfpMatrix;

  if (2 == iSignalCount)
  {
    kfpMatrix = reinterpret_cast<const float*>(kafParityMatrix2);
  }
  else if (3 == iSignalCount)
  {
    kfpMatrix = reinterpret_cast<const float*>(kafParityMatrix3);
  }
  else
  {
    kfpMatrix = nullptr;
  }

  return kfpMatrix;
}
