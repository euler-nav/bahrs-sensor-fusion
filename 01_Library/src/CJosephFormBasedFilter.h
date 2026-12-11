/// @file CJosephFormBasedFilter.h
/// @brief Implementation of the Kalman filter in Joseph's form.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_JOSEPH_FORM_BASED_FILTER_H
#define C_JOSEPH_FORM_BASED_FILTER_H

#include <stdint.h>
#include "CClosedLoopErrorStateKf.h"
#include "CBlockMatrixMap.h"
#include "NavigationUtilities.h"
#include "CObservationDatabase.h"

using namespace NNavigationUtilities;

/// @brief The class implements a covariance prediction and Kalman filter updates in Joseph form.
/// The class is derived from CClosedLoopErrorStateKf and implements the virtual methods
/// CClosedLoopErrorStateKf::predictCovariance() and CClosedLoopErrorStateKf::measurementUpdate().
/// @tparam tCovarianceType Type of the covariance matrix elements. Must be either float or double.
template<typename tCovarianceType, int iErrorStateLength, int iMaxObservationCount> class CJosephFormBasedFilter : public CClosedLoopErrorStateKf
{
public:

protected:
  // Some auxliary type definitions.
  typedef Eigen::Matrix<tCovarianceType, iErrorStateLength, iErrorStateLength> CCovarianceMatrix_t;
  typedef Eigen::Vector<tCovarianceType, iErrorStateLength> CErrorState_t;
  typedef CObservationDatabase<iErrorStateLength, iMaxObservationCount> CObservationDatabase_t;

  // Necessary "data" fields.
  CCovarianceMatrix_t oCovariance_;
  CErrorState_t oErrorState_;
  CObservationDatabase_t oObservationDatabase_;

private:

  /// @brief Predict covariance.
  void predictCovariance() final;

  /// @brief Do Kalman filter measurement update in Joseph form.
  void measurementUpdate() final;

  /// @brief Do chi square test on aprior residuals.
  void chiSquareTest();

  /// @brief Compute noise covariance matrix. Must be implemented in derived classes.
  /// @param orNoiseCovarianceMatrix  Reference to noise covariance matrix to be filled out.
  virtual void noiseCovarianceMatrix(CCovarianceMatrix_t& orNoiseCovarianceMatrix) = 0;

  /// @brief Compute the matrix A * dt. Must be implemented in derived classes.
  /// @param orTransitionMatrix Reference to the matrix to be filled out.
  virtual void systemMatrixTimesDeltaTime(CCovarianceMatrix_t& orTransitionMatrix) = 0;

  /// @brief Get a reference to the block map of the A * dt matrix.
  /// @return Reference to the block map.
  virtual const CBlockMatrixMap& getSystemMatrixBlockMap() = 0;

  /// @brief Get a reference to the block map of the A' * dt.
  /// @return Reference to the block map.
  virtual const CBlockMatrixMap& getTransposedSystemMatrixBlockMap() = 0;

  /// @brief Prepare observations, i. e. fill the observation database. Must be implemented in derevided classes.
  virtual void prepareObservations() = 0;

  /// @brief Apply correction to the state vector. Must be implemented in derived classes.
  virtual void correctTotalState() = 0;

};

template<typename tCovarianceType, int iErrorStateLength, int iMaxObservationCount>
void CJosephFormBasedFilter<tCovarianceType, iErrorStateLength, iMaxObservationCount>::predictCovariance()
{
  CCovarianceMatrix_t oTmpMat, oNewCovariance;
  const CBlockMatrixMap& korSysMatMap = getSystemMatrixBlockMap();
  const CBlockMatrixMap& korTransposedSysMatMap = getTransposedSystemMatrixBlockMap();

  systemMatrixTimesDeltaTime(oTmpMat);

  //
  // P_new = (I + A * dt) * P * (I + A * dt)' + Q
  //

  // Tmp = (I + A * dt) * P
  oNewCovariance = MatrixProductBlockLeft<tCovarianceType, iErrorStateLength, iErrorStateLength, iErrorStateLength>(oTmpMat, oCovariance_, korSysMatMap);
  oNewCovariance += oCovariance_;

  // Tmp1 = Tmp * (I + A * dt)'
  oTmpMat = MatrixProductBlockRight<tCovarianceType, iErrorStateLength, iErrorStateLength, iErrorStateLength>(oNewCovariance, oTmpMat.transpose(), korTransposedSysMatMap);
  oNewCovariance += oTmpMat;

  // P_new = Tmp1 + Q
  noiseCovarianceMatrix(oTmpMat);
  oNewCovariance += oTmpMat; // TODO: optimize this line

  oCovariance_ = oNewCovariance;
}

template<typename tCovarianceType, int iErrorStateLength, int iMaxObservationCount>
void CJosephFormBasedFilter<tCovarianceType, iErrorStateLength, iMaxObservationCount>::measurementUpdate()
{
  CCovarianceMatrix_t oNewCovariance_ = oCovariance_;

  prepareObservations();

  chiSquareTest();

  oErrorState_.setZero();

  for (int iIndex = 0; iIndex < oObservationDatabase_.GetCount(); ++iIndex)
  {
    typename CObservationDatabase_t::SObservation_t oObs = oObservationDatabase_.Get(iIndex);

    if (true == oObs.bValid_)
    {
      Eigen::Matrix<float, 1, iErrorStateLength> oMeasMatDotCovariance = oObs.oMeasMatrix_ * oNewCovariance_;
      float fInnovationVariance = (oMeasMatDotCovariance * oObs.oMeasMatrix_.transpose())(0, 0);

      fInnovationVariance += oObs.fMeasurementVariance_;

      if (fInnovationVariance > 0.0F)
      {
        Eigen::Matrix<float, iErrorStateLength, 1> oGain;

        //
        // P_new = (I - K H) P (I - K H)' + K R K'
        //

        float fOneByInnovationVariance = 1.0F / fInnovationVariance;

        oGain = oMeasMatDotCovariance.transpose() * fOneByInnovationVariance;

        oErrorState_ = oErrorState_ + oGain * (oObs.fInnovation_ - oObs.oMeasMatrix_ * oErrorState_);

        // We do not compute (I - K H) P (I - K H)' right away, because it requires 2*(n^3) multiplications.
        // The implemented optimization allows to reduce the number of multiplications to 3*(n^2).

        oNewCovariance_ -= (oGain * oMeasMatDotCovariance); // Compute (I - K H) P
        oNewCovariance_ -= ((oNewCovariance_ * oObs.oMeasMatrix_.transpose()) * oGain.transpose()); // Compute (I - K H) P (I - K H)'
        oNewCovariance_ += (oGain * oGain.transpose()) * oObs.fMeasurementVariance_; // Compute (I - K H) P (I - K H)' + K R K'
      }
    }
  }

  correctTotalState();
  oCovariance_ = oNewCovariance_;
}

template<typename tCovarianceType, int iErrorStateLength, int iMaxObservationCount>
void CJosephFormBasedFilter<tCovarianceType, iErrorStateLength, iMaxObservationCount>::chiSquareTest()
{
  for (int iIndex = 0; iIndex < oObservationDatabase_.GetCount(); ++iIndex)
  {
    typename CObservationDatabase_t::SObservation_t oObs = oObservationDatabase_.Get(iIndex);

    if ((true == oObs.bValid_) && (false == oObs.bForceSkipChi2_))
    {
      float fInnovationVariance = ((oObs.oMeasMatrix_ * oCovariance_) * oObs.oMeasMatrix_.transpose())(0, 0);
      fInnovationVariance += oObs.fMeasurementVarianceUnscaled_;

      if (9.0F * fInnovationVariance < std::fabs(oObs.fInnovation_ * oObs.fInnovation_))
      {
        oObservationDatabase_.SetInvalid(iIndex);
      }
    }
  }
}

#endif // C_JOSEPH_FORM_BASED_FILTER_H
