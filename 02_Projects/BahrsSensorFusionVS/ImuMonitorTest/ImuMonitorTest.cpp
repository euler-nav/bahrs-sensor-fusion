/// @file ImuMonitorTest.cpp
/// @brief Command-line test driver that runs the IMU monitor on recorded sensor CSV input.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include <iostream>
#include "CInputReader.h"
#include "ImuMonitorApi.h"
#include "CButterworthLowPassFilter2.h"

namespace
{

static constexpr uint64_t skuEpochDeltaTimeThreshold{ 1000U }; // microseconds

NImuMonitorApi::CRedundantInputDataBahrsV2 soMonitorInputBahrsV2;
NImuMonitorApi::CRedundantInputDataBahrsV2 soMonitorInputTmpBahrsV2;

NImuMonitorApi::CRedundantInputDataBahrsV3 soMonitorInputBahrsV3;
NImuMonitorApi::CRedundantInputDataBahrsV3 soMonitorInputTmpBahrsV3;

struct SImuPreFilters
{
  CButterworthLowPassFilter2 oFilteredSpecificForceX;
  CButterworthLowPassFilter2 oFilteredSpecificForceY;
  CButterworthLowPassFilter2 oFilteredSpecificForceZ;
};

std::array<SImuPreFilters, 3> soImuPreFilters;

std::size_t getIndexBySensorId(NFusionLibCommon::ESensorId eSensorId, int iBahrsVersion)
{
  std::size_t iIndex{ 0 };

  if (2 == iBahrsVersion)
  {
    switch (eSensorId)
    {
    case NFusionLibCommon::ESensorId::eScha63T:
      iIndex = std::size_t(0);
      break;
    case NFusionLibCommon::ESensorId::eIcm20789Imu1:
      iIndex = std::size_t(1);
      break;
    case NFusionLibCommon::ESensorId::eIcm20789Imu2:
      iIndex = std::size_t(2);
      break;
    default:
      assert(false);
      break;
    };
  }
  else if (3 == iBahrsVersion)
  {
    switch (eSensorId)
    {
    case NFusionLibCommon::ESensorId::eScha63T:
      iIndex = std::size_t(0);
      break;
    case NFusionLibCommon::ESensorId::eBmi270:
      iIndex = std::size_t(1);
      break;
    case NFusionLibCommon::ESensorId::eAsm330:
      iIndex = std::size_t(2);
      break;
    default:
      assert(false);
      break;
    };
  }
  else
  {
    assert(false);
  }

  return iIndex;
}

NFusionLibCommon::SImuMeasurement applyImuPreFilter(const NFusionLibCommon::SImuMeasurement& korImuMeasurement, int iBahrsVersion)
{
  auto getFilteredMeasurement = [](const NFusionLibCommon::SImuMeasurement& korImuMeasurement, std::size_t kiInd) -> NFusionLibCommon::SImuMeasurement
    {
      auto oFilteredMeasurement = korImuMeasurement;

      soImuPreFilters[kiInd].oFilteredSpecificForceX.Add(korImuMeasurement.fSpecificForceX_);
      soImuPreFilters[kiInd].oFilteredSpecificForceY.Add(korImuMeasurement.fSpecificForceY_);
      soImuPreFilters[kiInd].oFilteredSpecificForceZ.Add(korImuMeasurement.fSpecificForceZ_);
      oFilteredMeasurement.fSpecificForceX_ = soImuPreFilters[kiInd].oFilteredSpecificForceX.Get();
      oFilteredMeasurement.fSpecificForceY_ = soImuPreFilters[kiInd].oFilteredSpecificForceY.Get();
      oFilteredMeasurement.fSpecificForceZ_ = soImuPreFilters[kiInd].oFilteredSpecificForceZ.Get();

      return oFilteredMeasurement;
    };

  const std::size_t kiInd = getIndexBySensorId(korImuMeasurement.eSensorId_, iBahrsVersion);

  return getFilteredMeasurement(korImuMeasurement, kiInd);
}

void createMonitorInputSnapshot(int iBahrsVersion)
{
  if (2 == iBahrsVersion)
  {
    soMonitorInputBahrsV2 = soMonitorInputTmpBahrsV2;
    soMonitorInputTmpBahrsV2 = NImuMonitorApi::CRedundantInputDataBahrsV2();
  }
  else if (3 == iBahrsVersion)
  {
    soMonitorInputBahrsV3 = soMonitorInputTmpBahrsV3;
    soMonitorInputTmpBahrsV3 = NImuMonitorApi::CRedundantInputDataBahrsV3();
  }
  else
  {
    assert(false);
  }
}

void bufferMonitorInput(const NFusionLibCommon::SImuMeasurement& korImuMeasurement, int iBahrsVersion)
{
  if (2 == iBahrsVersion)
  {
    const auto oFilteredMeasurement = applyImuPreFilter(korImuMeasurement, iBahrsVersion);
    soMonitorInputTmpBahrsV2.Set(oFilteredMeasurement);
  }
  else if (3 == iBahrsVersion)
  {
    const auto oFilteredMeasurement = applyImuPreFilter(korImuMeasurement, iBahrsVersion);
    soMonitorInputTmpBahrsV3.Set(oFilteredMeasurement);
  }
  else
  {
    assert(false);
  }
}

bool processImuMessage(const NFusionLibCommon::SImuMeasurement& korImuMeasurement, int iBahrsVersion)
{
  bool bRunMonitor{ false };
  static uint64_t uPreviousEpochTimestampUs{ 0U };

  if ((korImuMeasurement.uTimestampUs_ - uPreviousEpochTimestampUs) >= skuEpochDeltaTimeThreshold)
  {
    // Next epoch started
    createMonitorInputSnapshot(iBahrsVersion);
    uPreviousEpochTimestampUs = korImuMeasurement.uTimestampUs_;
    bRunMonitor = true;
  }

  bufferMonitorInput(korImuMeasurement, iBahrsVersion);

  return bRunMonitor;
}

void runImuMonitor(int iBahrsVersion)
{
  if (2 == iBahrsVersion)
  {
    NImuMonitorApi::ImuMonitorRun(soMonitorInputBahrsV2);
    NImuMonitorApi::ImuMonitorWriteDebugOutputBahrsV2();
  }
  else if (3 == iBahrsVersion)
  {
    NImuMonitorApi::ImuMonitorRun(soMonitorInputBahrsV3);
    NImuMonitorApi::ImuMonitorWriteDebugOutputBahrsV3();
  }
  else
  {
    assert(false);
  }
}

} // namespace

int main(int argc, char* argv[])
{
  if (argc != 3)
  {
    std::cout << "Wrong cmd arguments. Please specify input file name and BAHRS HW version (version 2 or version 3)!" << std::endl;
    return 1;
  }

  CInputReader oInputReader(argv[1]);
  bool bRunMonitor;
  const int kiBahrsVersion{std::atoi(argv[2])};

  using NFusionLibCommon::ESensorId;

  // Configure IMU pre-filtering

  auto configureImuPreFilter = [](int iSensorIndex, float fCutoffFrequencyHz, float fSamplingFrequencyHz)
    {
      soImuPreFilters[iSensorIndex].oFilteredSpecificForceX.Configure(fCutoffFrequencyHz, fSamplingFrequencyHz);
      soImuPreFilters[iSensorIndex].oFilteredSpecificForceY.Configure(fCutoffFrequencyHz, fSamplingFrequencyHz);
      soImuPreFilters[iSensorIndex].oFilteredSpecificForceZ.Configure(fCutoffFrequencyHz, fSamplingFrequencyHz);
    };

  if (2 == kiBahrsVersion)
  {
    configureImuPreFilter(0, 10.0F, 200.0F);
    configureImuPreFilter(1, 3.0F, 200.0F);
    configureImuPreFilter(2, 3.0F, 200.0F);
  }
  else if (3 == kiBahrsVersion)
  {
    configureImuPreFilter(0, 10.0F, 200.0F);
    configureImuPreFilter(1, 10.0F, 200.0F);
    configureImuPreFilter(2, 10.0F, 200.0F);
  }
  else
  {
    std::cout << "Invalid BAHRS HW version specified. Please specify version 2 or version 3!" << std::endl;
    return 1;
  }

  while (false == oInputReader.Eof())
  {
    ESensorId eMsgType { ESensorId::eUnknown };
    
    // Get sensor message
    if (true == oInputReader.ReadNextLine(eMsgType))
    {
      bRunMonitor = false;

      if (NFusionLibCommon::isInertialSensor(eMsgType))
      {
        bRunMonitor = processImuMessage(oInputReader.GetLatestImuData(), kiBahrsVersion);

        if (true == bRunMonitor)
        {
          runImuMonitor(kiBahrsVersion);
        }
      }
    }
  }

  return 0;
}

