/// @file CClosedLoopErrorStateKf.cpp
/// @brief Implementation of the generic closed loop error state Kalman filter routine.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CClosedLoopErrorStateKf.h"

void CClosedLoopErrorStateKf::Step(uint64_t uTimeUs)
{
  uTimeOfCallUs_ = uTimeUs;

  selectMode();

  switch (eFilterMode_)
  {
  case EFilterModes::IDLE:
    // Do nothing
    break;
  case EFilterModes::INIT:
    // Initialize filter.
    init();
    break;
  case EFilterModes::RUNNING:
    // Estimation routine.
    predictState();

    predictCovariance();

    measurementUpdate();

    postUpdateActions();
    break;
  default:
    break;
  }

  prepareOutput();

}
