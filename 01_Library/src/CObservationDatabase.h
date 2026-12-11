/// @file CObservationDatabase.h
/// @brief Observation database used as an interface between a generic Kalman filter and a state model.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_OBSERVATION_DATABASE_H
#define C_OBSERVATION_DATABASE_H

#include <array>
#include "Eigen/Dense"

/// @brief A struct representing a single observation used by a Kalman filter.
template<int iErrorStateLength> struct SObservation
{
  SObservation();

  float fMeasurement_{ 0.0F };                             ///< Measured value.
  float fApproximation_{ 0.0F };                           ///< Approximated value, i. e. derived from the state vector prediction.
  float fInnovation_{ 0.0F };                              ///< Innovation, i. e. measured value - approximated value.
  float fMeasurementVariance_{ 0.0F };                     ///< Measurement variance, used by the Kalman filter.
  float fMeasurementVarianceUnscaled_{ 0.0F };             ///< Unscaled measurement variance, used by chi square test, etc.
  Eigen::Matrix<float, 1, iErrorStateLength> oMeasMatrix_; ///< Measurement matrix.
  bool bForceSkipChi2_{ false };                           ///< A flag to force skipping chi square test for this observation.
  bool bValid_{ false };                                   ///< Validity flag.
};

/// @brief Observation database template.
template<int iErrorStateLength, int iMaxObservationCount> class CObservationDatabase
{
public:
  CObservationDatabase() = default;

  typedef SObservation<iErrorStateLength> SObservation_t;

  /// @brief Add observation to the database.
  /// @param fMeasurement Measured value.
  /// @param fApproximation Approximated value, i. e. derived from the state vector prediction.
  /// @param fMeasurementVariance Measurement variance, used by the Kalman filter.
  /// @param fVarianceScale Variance scale factor.
  /// @param korMeasMatrix Measurement matrix.
  /// @param bForceSkipChi2 A flag to force skipping chi square test for this observation.
  /// @return True -- success, false -- failure.
  bool Add(float fMeasurement,
           float fApproximation,
           float fMeasurementVariance,
           float fVarianceScale,
           const Eigen::Matrix<float, 1, iErrorStateLength>& korMeasMatrix,
           bool bForceSkipChi2 = false);

  /// @brief Get observation by its index.
  /// @param iIndex Index to retrieve.
  /// @return Observation with the index iIndex
  SObservation_t Get(int iIndex);

  /// @brief Clear the observation database.
  void Clear();

  /// @brief Get number of observation in the database.
  /// @return Current number of observations.
  int GetCount();

  /// @brief Mark the observation invalid.
  /// @param iIndex Index of the observation to be marked invalid.
  void SetInvalid(int iIndex);

protected:

private:
  std::array<SObservation_t, iMaxObservationCount> aoObservations_; ///< Observation storage.
  int iCount_ { 0 }; ///< Observation count.
};

template<int iErrorStateLength>
SObservation<iErrorStateLength>::SObservation()
{
  oMeasMatrix_.setZero();
}

template<int iErrorStateLength, int iMaxObservationCount>
bool CObservationDatabase<iErrorStateLength, iMaxObservationCount>::Add(float fMeasurement,
                                                                        float fApproximation,
                                                                        float fMeasurementVariance,
                                                                        float fVarianceScale,
                                                                        const Eigen::Matrix<float, 1, iErrorStateLength>& korMeasMatrix,
                                                                        bool bForceSkipChi2)
{
  bool bStatus;

  if ( iCount_ < static_cast<int>(aoObservations_.size()) )
  {
    aoObservations_[iCount_].fMeasurement_ = fMeasurement;
    aoObservations_[iCount_].fApproximation_ = fApproximation;
    aoObservations_[iCount_].fInnovation_ = fMeasurement - fApproximation;
    aoObservations_[iCount_].fMeasurementVariance_ = fVarianceScale * fMeasurementVariance;
    aoObservations_[iCount_].fMeasurementVarianceUnscaled_ = fMeasurementVariance;
    aoObservations_[iCount_].oMeasMatrix_ = korMeasMatrix;
    aoObservations_[iCount_].bForceSkipChi2_ = bForceSkipChi2;
    aoObservations_[iCount_].bValid_ = true;

    ++iCount_;
    bStatus = true;
  }
  else
  {
    bStatus = false;
  }

  return bStatus;
}

template<int iErrorStateLength, int iMaxObservationCount>
typename CObservationDatabase<iErrorStateLength, iMaxObservationCount>::SObservation_t CObservationDatabase<iErrorStateLength, iMaxObservationCount>::Get(int iIndex)
{
  SObservation_t oObservation;

  if ((iIndex >= 0) && (iIndex < static_cast<int>(aoObservations_.size())))
  {
    oObservation = aoObservations_[iIndex];
  }

  return oObservation;
}

template<int iErrorStateLength, int iMaxObservationCount>
void CObservationDatabase<iErrorStateLength, iMaxObservationCount>::Clear()
{
  for (auto& orObservation : aoObservations_)
  {
    orObservation.bValid_ = false;
  }

  iCount_ = 0;
}

template<int iErrorStateLength, int iMaxObservationCount>
int CObservationDatabase<iErrorStateLength, iMaxObservationCount>::GetCount()
{
  return iCount_;
}

template<int iErrorStateLength, int iMaxObservationCount>
void CObservationDatabase<iErrorStateLength, iMaxObservationCount>::SetInvalid(int iIndex)
{
  if ((iIndex >= 0) && (iIndex < static_cast<int>(aoObservations_.size())))
  {
    aoObservations_[iIndex].bValid_ = false;
  }
}

#endif // C_OBSERVATION_DATABASE_H
