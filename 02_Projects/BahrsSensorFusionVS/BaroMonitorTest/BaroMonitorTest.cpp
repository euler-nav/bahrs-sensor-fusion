/// @file BaroMonitorTest.cpp
/// @brief Command-line test driver that runs the barometer monitor on recorded sensor CSV input.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include <iostream>
#include "CInputReader.h"
#include "BarometerMonitorApi.h"

namespace
{

static constexpr uint64_t skuEpochDeltaTimeThreshold{ 35000U }; // close to sensor polling rate 25Hz

NBaroMonitorApi::CRedundantInputDataBahrsV2 soMonitorInputBahrsV2;
NBaroMonitorApi::CRedundantInputDataBahrsV2 soMonitorInputTmpBahrsV2;

NBaroMonitorApi::CRedundantInputDataBahrsV3 soMonitorInputBahrsV3;
NBaroMonitorApi::CRedundantInputDataBahrsV3 soMonitorInputTmpBahrsV3;

void createMonitorInputSnapshot(int iBahrsVersion)
{
  if (2 == iBahrsVersion)
  {
    soMonitorInputBahrsV2 = soMonitorInputTmpBahrsV2;
    soMonitorInputTmpBahrsV2 = NBaroMonitorApi::CRedundantInputDataBahrsV2();
  }
  else if (3 == iBahrsVersion)
  {
    soMonitorInputBahrsV3 = soMonitorInputTmpBahrsV3;
    soMonitorInputTmpBahrsV3 = NBaroMonitorApi::CRedundantInputDataBahrsV3();
  }
  else
  {
    assert(false);
  }
}

void bufferMonitorInput(const NFusionLibCommon::SBarometerData& korPressureMeasurement, int iBahrsVersion)
{
  if (2 == iBahrsVersion)
  {
    soMonitorInputTmpBahrsV2.Set(korPressureMeasurement);
  }
  else if (3 == iBahrsVersion)
  {
    soMonitorInputTmpBahrsV3.Set(korPressureMeasurement);
  }
  else
  {
    assert(false);
  }
}

bool processPressureMessage(const NFusionLibCommon::SBarometerData& korPressureMeasurement, int iBahrsVersion)
{
  bool bRunMonitor{ false };
  static uint64_t uPreviousEpochTimestampUs{ 0U };

  if ((korPressureMeasurement.uTimestampUs_ - uPreviousEpochTimestampUs) >= skuEpochDeltaTimeThreshold)
  {
    // Next epoch started
    createMonitorInputSnapshot(iBahrsVersion);
    uPreviousEpochTimestampUs = korPressureMeasurement.uTimestampUs_;
    bRunMonitor = true;
  }

  bufferMonitorInput(korPressureMeasurement, iBahrsVersion);

  return bRunMonitor;
}

void runBarometerMonitor(int iBahrsVersion)
{
  if (2 == iBahrsVersion)
  {
    NBaroMonitorApi::BarometerMonitorRun(soMonitorInputBahrsV2);
#ifdef _MSC_VER
    NBaroMonitorApi::BarometerMonitorWriteDebugOutputBahrsV2();
#endif // _MSC_VER
  }
  else if (3 == iBahrsVersion)
  {
    NBaroMonitorApi::BarometerMonitorRun(soMonitorInputBahrsV3);
#ifdef _MSC_VER
    NBaroMonitorApi::BarometerMonitorWriteDebugOutputBahrsV3();
#endif // _MSC_VER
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

  while (false == oInputReader.Eof())
  {
    ESensorId eMsgType { ESensorId::eUnknown };
    
    // Get sensor message
    if (true == oInputReader.ReadNextLine(eMsgType))
    {
      bRunMonitor = false;

      if (NFusionLibCommon::isPressureSensor(eMsgType))
      {
        bRunMonitor = processPressureMessage(oInputReader.GetLatestPressureData(), kiBahrsVersion);

        if (true == bRunMonitor)
        {
          runBarometerMonitor(kiBahrsVersion);
        }
      }
    }
  }

  return 0;
}

