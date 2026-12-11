/// @file BahrsFilterTest.cpp
/// @brief Command-line test driver that runs the BAHRS and magnetic heading filters on recorded sensor CSV input.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include <iostream>
#include "CBahrsFilter.h"
#include "CMagneticHeadingFilter.h"
#include "CInputReader.h"
#include "CBahrsCsvWriter.h"
#include "CMagneticHeadingCsvWriter.h"
#include "NavigationUtilities.h"
#include "MeasurementStructs.h"
#include <string>

static uint32_t suCurrentTimestampUs{ 456U };
static CBahrsCsvWriter* sopBahrsCsvWriter{ nullptr };
static CBahrsFilter* sopBahrsFilter;
static CMagneticHeadingFilter* sopMagneticHeadingFilter;

static void task5Ms();
static void handleImuDataEvent(const NFusionLibCommon::SImuMeasurement& korImuMeasurement);
static void handleBarometerDataEvent(const NFusionLibCommon::SBarometerData& korPressureMeasurement);

static bool cmdArgToInt(const char* kcpStr, int& integerValue)
{
  bool bStatus = true;

  try
  {
    integerValue = std::stoi(kcpStr);
  }
  catch (const std::invalid_argument& orException)
  {
    (void)orException;
    std::cerr << "Invalid CMD argument: " << kcpStr << " is not an integer." << std::endl;
    bStatus = false;
  }
  catch (const std::out_of_range& orException)
  {
    (void)orException;
    std::cerr << "Invalid CMD argument: " << kcpStr << " is out of range." << std::endl;
    bStatus = false;
  }

  return bStatus;
}

int main(int argc, char* argv[])
{
  if (argc != 7)
  {
    std::cout << "Wrong cmd arguments. Plese specify:\n"
                 " 1) input file"
                 " 2) BAHRS filter output file \n"
                 " 3) magnetic heading filter output file \n"
                 " 4) ID of IMU to use \n"
                 " 5) ID of pressure sensor to use \n"
                 " 6) ID of magnetometer to use \n"
                 << std::endl;
    return 1;
  }

  CBahrsCsvWriter oBahrsResultWriter(argv[2]);

  if (false == oBahrsResultWriter.IsOpen())
  {
    return 1;
  }

  CMagneticHeadingCsvWriter oMagneticHeadingResultWriter(argv[3]);

  if (false == oMagneticHeadingResultWriter.IsOpen())
  {
    return 1;
  }

  int iImuToUse, iPressureSensorToUse, iMagnetometerToUse;

  if (!cmdArgToInt(argv[4], iImuToUse) || !cmdArgToInt(argv[5], iPressureSensorToUse) || !cmdArgToInt(argv[6], iMagnetometerToUse))
  {
    return 1;
  }

  sopBahrsCsvWriter = &oBahrsResultWriter;

  CInputReader oInputReader(argv[1]);
  NFusionLibCommon::SMagnetometerData oMagnetometerData;
  NFusionLibCommon::SImuMeasurement oImuMeasurement;
  NFusionLibCommon::SBarometerData oPressureMeasurement;
  NFusionLibCommon::SMeasurementBase* opLatestMeasurement{ nullptr };
  uint64_t uLatestReceivedTimestampUs{ 0U };
  const uint64_t kuTaskPeriodUs{ 5000U };

  using NFusionLibCommon::ESensorId;

  const ESensorId keImuToUse = static_cast<ESensorId>(iImuToUse);
  const ESensorId kePressureSensorToUse = static_cast<ESensorId>(iPressureSensorToUse);
  const ESensorId keMagnetometerToUse = static_cast<ESensorId>(iMagnetometerToUse);

  if (!isInertialSensor(keImuToUse))
  {
    std::cerr << "Invalid IMU sensor ID: " << iImuToUse << std::endl;
    return 1;
  }

  if (!isPressureSensor(kePressureSensorToUse))
  {
    std::cerr << "Invalid pressure sensor ID: " << iPressureSensorToUse << std::endl;
    return 1;
  }

  if (!isMagneticSensor(keMagnetometerToUse))
  {
    std::cerr << "Invalid magnetometer sensor ID: " << iMagnetometerToUse << std::endl;
    return 1;
  }

  sopBahrsFilter = new CBahrsFilter(keImuToUse, kePressureSensorToUse);

  if (sopBahrsFilter == nullptr)
  {
    std::cerr << "Failed to instantiate BAHRS filter" << std::endl;
    return 1;
  }

  sopMagneticHeadingFilter = new CMagneticHeadingFilter(keMagnetometerToUse);

  if (sopMagneticHeadingFilter == nullptr)
  {
    std::cerr << "Failed to instantiate magnetic heading filter" << std::endl;
    delete sopBahrsFilter;
    return 1;
  }

  while (false == oInputReader.Eof())
  {
    ESensorId eMsgType { ESensorId::eUnknown };
    
    // Get sensor message
    if (true == oInputReader.ReadNextLine(eMsgType))
    {
      if (isInertialSensor(eMsgType))
      {
        oImuMeasurement = oInputReader.GetLatestImuData();
        opLatestMeasurement = &oImuMeasurement;
      }
      else if (isPressureSensor(eMsgType))
      {
        oPressureMeasurement = oInputReader.GetLatestPressureData();
        opLatestMeasurement = &oPressureMeasurement;
      }
      else if (isMagneticSensor(eMsgType))
      {
        oMagnetometerData = oInputReader.GetLatestMagnetometerData();
        opLatestMeasurement = &oMagnetometerData;
      }
      else
      {
        // do nothing
      }

      // Provide data to the filter
      if (ESensorId::eUnknown != eMsgType)
      {
        if ((opLatestMeasurement != nullptr) && (opLatestMeasurement->uTimestampUs_ > uLatestReceivedTimestampUs))
        {
          uLatestReceivedTimestampUs = opLatestMeasurement->uTimestampUs_;
        }

        //
        // Do cyclically triggered actions
        //

        while (suCurrentTimestampUs < uLatestReceivedTimestampUs)
        {
          task5Ms();
          suCurrentTimestampUs += kuTaskPeriodUs;
        }

        if (isInertialSensor(eMsgType))
        {
          handleImuDataEvent(oImuMeasurement);
        }
        else if (isPressureSensor(eMsgType))
        {
          handleBarometerDataEvent(oPressureMeasurement);
        }
        else if (isMagneticSensor(eMsgType))
        {
          if (keMagnetometerToUse == oMagnetometerData.eSensorId_)
          {
            sopMagneticHeadingFilter->PrepareInputs();
            sopMagneticHeadingFilter->Step(oMagnetometerData.uTimestampUs_, oMagnetometerData);

            oMagneticHeadingResultWriter.Write(sopMagneticHeadingFilter->GetOutput());
          }
        }
        else
        {
          // do nothing
        }
      }
    }
  }

  if (nullptr != sopBahrsFilter)
  {
    delete sopBahrsFilter;
  }

  if (nullptr != sopMagneticHeadingFilter)
  {
    delete sopMagneticHeadingFilter;
  }

  return 0;
}

void task5Ms()
{
  static uint32_t uCounter{ 0U };

  if (uCounter % 2 == 0)
  {
    sopBahrsFilter->PrepareInputs();
    sopBahrsFilter->Step(suCurrentTimestampUs);
    sopBahrsFilter->CompleteEpoch();

    auto oOutput = sopBahrsFilter->GetOutput();

    // Provide input to the magnetic heading filter
    if ((oOutput.eFilterMode_ == CClosedLoopErrorStateKfApi::EFilterModes::RUNNING) ||
        (oOutput.eFilterMode_ == CClosedLoopErrorStateKfApi::EFilterModes::IDLE))
    {
      float fRoll, fPitch, fYaw;

      NNavigationUtilities::EulerFromQuaternion(oOutput.oState_.oQuaternionBodyToNed_, fRoll, fPitch, fYaw);
      sopMagneticHeadingFilter->SetInput(oOutput.uTimestampUs_, fRoll, fPitch);
    }

    sopBahrsCsvWriter->Write(oOutput);
  }

  ++uCounter;
}

void handleImuDataEvent(const NFusionLibCommon::SImuMeasurement& korImuMeasurement)
{
  if (korImuMeasurement.bValid_ && (korImuMeasurement.eSensorId_ == sopBahrsFilter->keImuId_))
  {
    sopBahrsFilter->SetInput(korImuMeasurement);
  }
}

void handleBarometerDataEvent(const NFusionLibCommon::SBarometerData& korPressureMeasurement)
{
  if (korPressureMeasurement.bValid_ && (korPressureMeasurement.eSensorId_ == sopBahrsFilter->kePressureSensorId_))
  {
    sopBahrsFilter->SetInput(korPressureMeasurement);
  }
}

