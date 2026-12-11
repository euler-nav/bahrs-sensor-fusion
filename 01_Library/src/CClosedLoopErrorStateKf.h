/// @file CClosedLoopErrorStateKf.h
/// @brief Declaration of the generic closed-loop state estimation filter/routine interface.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_CLOSED_LOOP_ERROR_STATE_KF_H
#define C_CLOSED_LOOP_ERROR_STATE_KF_H

#include <stdint.h>
#include "ClosedLoopErrorStateKfApi.h"

/// @brief This class implements a common closed-loop error state filtering routine.
/// Child classes need to provide implementations of all the application-specific routines.
/// For more information on the generic navigation routine @see https://navigation-expert.com/integrated_multisensor_navigation.
class CClosedLoopErrorStateKf
{
public: 
  using EFilterModes = CClosedLoopErrorStateKfApi::EFilterModes;

  /// @brief Default constructor. Does nothing.
  CClosedLoopErrorStateKf() = default;

  ~CClosedLoopErrorStateKf() = default;
  
  /// @brief The implementation of the generic state estimation routine.
  /// @param uTimeUs Time of the call to the routine.
  void Step(uint64_t uTimeUs);

protected:
  EFilterModes eFilterMode_ { EFilterModes::INIT }; ///< Filter mode.
  uint64_t uTimeOfCallUs_ { 0U }; ///< Time of the call to the Step() routine.

private:
  /// @brief Select filter mode in the beginning of a new epoch.
  virtual void selectMode() = 0;
  
  /// @brief Initialize filter.
  virtual void init() = 0;
  
  /// @brief Predict the state vector.
  virtual void predictState() = 0;
  
  /// @brief Predict the covariance matrix.
  virtual void predictCovariance() = 0;
  
  /// @brief Do measurement update.
  virtual void measurementUpdate() = 0;

  /// @brief Actions to be performed after measurement updates.
  virtual void postUpdateActions() = 0;
  
  /// @brief Prepare filter output.
  virtual void prepareOutput() = 0;

};

#endif // C_CLOSED_LOOP_ERROR_STATE_KF_H

