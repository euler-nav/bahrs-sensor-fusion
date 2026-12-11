/// @file BahrsSystemSimulation.cpp
/// @brief System simulation that runs three BAHRS filters and three magnetic heading filters on recorded sensor CSV input.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include <iostream>
#include "BahrsFilterApi.h"
#include "MagneticHeadingFilterApi.h"
#include "ImuMonitorApi.h"
#include "BarometerMonitorApi.h"
#include "AttitudeMonitorApi.h"
#include "VerticalChannelMonitorApi.h"
#include "MagneticHeadingMonitorApi.h"
#include "CInputReader.h"
#include "CBahrsCsvWriter.h"
#include "CMagneticHeadingCsvWriter.h"
#include "NavigationUtilities.h"
#include <string>

namespace
{

uint32_t suCurrentTimestampUs{ 456U };
NBaroMonitorApi::CRedundantInputDataBahrsV2 soBaroMonitorInputBahrsV2;
NBaroMonitorApi::CRedundantInputDataBahrsV3 soBaroMonitorInputBahrsV3;
NImuMonitorApi::CRedundantInputDataBahrsV2 soMonitorInputBahrsV2;
NImuMonitorApi::CRedundantInputDataBahrsV3 soMonitorInputBahrsV3;

void task5Ms(int iBahrsVersion);
void handleImuDataEvent(const NFusionLibCommon::SImuMeasurement& korImuMeasurement, int iBahrsVersion);
void handleBarometerDataEvent(const NFusionLibCommon::SBarometerData& korPressureMeasurement, int iBahrsVersion);
void setImuMonitorInput(const NFusionLibCommon::SImuMeasurement& korImuMeasurement, int iBahrsVersion);
void runImuMonitor(int iBahrsVersion);
void setBarometerMonitorInput(const NFusionLibCommon::SBarometerData& korPressureMeasurement, int iBahrsVersion);
NBaroMonitorApi::COutputData runBarometerMonitor(int iBahrsVersion);

std::array<CBahrsCsvWriter, 3> soBahrsFilterWriters{ std::string("bahrs_sys_sim_bahrs_filter_1_out.csv"),
                                                     std::string("bahrs_sys_sim_bahrs_filter_2_out.csv"),
                                                     std::string("bahrs_sys_sim_bahrs_filter_3_out.csv") };

std::array<CMagneticHeadingCsvWriter, 3> soMagneticHeadingFilterWriters{ std::string("magnetic_heading_filter_1_out.csv"),
                                                                         std::string("magnetic_heading_filter_2_out.csv"),
                                                                         std::string("magnetic_heading_filter_3_out.csv") };

constexpr uint32_t skuMagneticHeadingMonitorTaskDivider{ 20U };
constexpr std::array<NFusionLibCommon::ESensorId, 3> skoMagneticHeadingFilterIds{
  NFusionLibCommon::ESensorId::eMagneticHeadingFilter1,
  NFusionLibCommon::ESensorId::eMagneticHeadingFilter2,
  NFusionLibCommon::ESensorId::eMagneticHeadingFilter3 };

uint64_t suLastMagneticHeadingMonitorEpochUs{ 0U };

bool checkPressureSignals(NFusionLibCommon::ESensorId eBarometerId, const NBaroMonitorApi::COutputData& oMonitorResult)
{
  bool bRetVal;

  using EPressureSignals = NBaroMonitorApi::COutputData::EScalarSignals;
  using EDetectionResult = NBaroMonitorApi::COutputData::EDetectionResult;
  using EIsolationResult = NBaroMonitorApi::COutputData::EIsolationResult;

  const auto& korSignal = oMonitorResult.GetSignal(EPressureSignals::ePressure);

  if (korSignal.bValid_)
  {
    if (korSignal.eDetectionResults_ == EDetectionResult::eGood)
    {
      // No fault detected, all sensors are good
      bRetVal = true;
    }
    else if ((korSignal.eDetectionResults_ == EDetectionResult::eFailure) && (korSignal.eIsolationResults_ == EIsolationResult::eGood))
    {
      // An alarm was raised, but failed sensor was isolated successfully.
      if (korSignal.eIsolatedSensor_ != eBarometerId)
      {
        bRetVal = true;
      }
      else
      {
        // This sensor failed
        bRetVal = false;
      }
    }
    else
    {
      // Signal is likely not safe
      bRetVal = false;
    }
  }
  else
  {
    bRetVal = false;
  }

  return bRetVal;
}

bool isAttitudeDataSafe(NFusionLibCommon::ESensorId eSensorId, const NAttitudeMonitorApi::COutputData& korMonitorOutput)
{
  assert(NAttitudeMonitorApi::CRedundantInputData::IsSensorSupported(eSensorId));

  static const auto skoSignals = NAttitudeMonitorApi::COutputData::SLabeledArrayStruct::GetSensorLabels();
  using EDetectionResult = NAttitudeMonitorApi::COutputData::EDetectionResult;
  using EIsolationResult = NAttitudeMonitorApi::COutputData::EIsolationResult;

  bool bIsAttitudeDatasetSafe{ true };

  for (auto eSignal : skoSignals)
  {
    const auto& korSignal = korMonitorOutput.GetSignal(eSignal);

    if (false == ((korSignal.eDetectionResults_ == EDetectionResult::eGood) ||
                  ((korSignal.eDetectionResults_ == EDetectionResult::eFailure) &&
                   (korSignal.eIsolationResults_ == EIsolationResult::eGood) &&
                   (korSignal.eIsolatedSensor_ != eSensorId))))
    {
      bIsAttitudeDatasetSafe = false;
      break;
    }
  }

  return bIsAttitudeDatasetSafe;
}

bool cmdArgToInt(const char* kcpStr, int& integerValue)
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

using BahrsFilterSetImuInputFuncPointer = void (*)(const NFusionLibCommon::SImuMeasurement&, uint32_t);
using BahrsFilterSetPressureInputFuncPointer = void (*)(const NFusionLibCommon::SBarometerData&, uint32_t);
using BahrsFilterPrepareInputsFuncPointer = void (*)(uint32_t);
using BahrsFilterStepFuncPointer = void (*)(uint64_t, uint32_t);
using BahrsFilterCompleteEpochFuncPointer = void (*)(uint32_t);
using BahrsFilterGetOutputFuncPointer = NBahrsFilterApi::SOutputData(*)(uint32_t);
using BahrsFilterGetCountFuncPointer = uint32_t(*)();

using MagneticHeadingFilterSetInputFuncPointer = void (*)(uint64_t, float, float, uint32_t);
using MagneticHeadingFilterPrepareInputsFuncPointer = void (*)(uint32_t);
using MagneticHeadingFilterStepFuncPointer = void (*)(uint64_t, const NFusionLibCommon::SMagnetometerData&, uint32_t);
using MagneticHeadingFilterGetOutputFuncPointer = NMagneticHeadingFilterApi::SOutputData(*)(uint32_t);
using MagneticHeadingFilterGetCountFuncPointer = uint32_t(*)();
using MagneticHeadingMonitorRunFuncPointer = NMagneticHeadingMonitorApi::COutputData(*)(const NMagneticHeadingMonitorApi::CRedundantInputData&);
using MagneticHeadingMonitorWriteDebugOutputFuncPointer = void(*)();

// Function pointers storage
BahrsFilterSetImuInputFuncPointer      pBahrsFilterSetImuInput = nullptr;
BahrsFilterSetPressureInputFuncPointer pBahrsFilterSetPressureInput = nullptr;
BahrsFilterPrepareInputsFuncPointer    pBahrsFilterPrepareInputs = nullptr;
BahrsFilterStepFuncPointer             pBahrsFilterStep = nullptr;
BahrsFilterCompleteEpochFuncPointer    pBahrsFilterCompleteEpoch = nullptr;
BahrsFilterGetOutputFuncPointer        pBahrsFilterGetOutput = nullptr;
BahrsFilterGetCountFuncPointer         pBahrsFilterGetCount = nullptr;

MagneticHeadingFilterSetInputFuncPointer      pMagneticHeadingFilterSetInput = nullptr;
MagneticHeadingFilterPrepareInputsFuncPointer pMagneticHeadingFilterPrepareInputs = nullptr;
MagneticHeadingFilterStepFuncPointer          pMagneticHeadingFilterStep = nullptr;
MagneticHeadingFilterGetOutputFuncPointer     pMagneticHeadingFilterGetOutput = nullptr;
MagneticHeadingFilterGetCountFuncPointer      pMagneticHeadingFilterGetCount = nullptr;
MagneticHeadingMonitorRunFuncPointer          pMagneticHeadingMonitorRun = nullptr;
MagneticHeadingMonitorWriteDebugOutputFuncPointer pMagneticHeadingMonitorWriteDebugOutput = nullptr;

NMagneticHeadingMonitorApi::CRedundantInputData buildMagneticHeadingMonitorInput(uint64_t uPreviousMonitorEpochUs)
{
  NMagneticHeadingMonitorApi::CRedundantInputData oMonitorInput;

  for (uint32_t uFilterIndex = 0U; uFilterIndex < pMagneticHeadingFilterGetCount(); ++uFilterIndex)
  {
    const auto oMagneticHeadingOutput = pMagneticHeadingFilterGetOutput(uFilterIndex);
    NMagneticHeadingMonitorApi::CRedundantInputData::DataType oMagneticHeadingData;

    oMagneticHeadingData.eSensorId_ = skoMagneticHeadingFilterIds[uFilterIndex];

    if (oMagneticHeadingOutput.bValid_ &&
        (oMagneticHeadingOutput.uTimestampUs_ > uPreviousMonitorEpochUs))
    {
      oMagneticHeadingData.uTimestampUs_ = oMagneticHeadingOutput.uTimestampUs_;
      oMagneticHeadingData.fMagneticHeading_ = oMagneticHeadingOutput.fMagneticHeading_;
      oMagneticHeadingData.bValid_ = true;
    }

    oMonitorInput.Set(oMagneticHeadingData);
  }

  return oMonitorInput;
}

void initFilterApiForHardwareVersion(int iBahrsVersion)
{
  if (2 == iBahrsVersion)
  {
    pBahrsFilterSetImuInput = NBahrsFilterApi::NBahrsV2::BahrsFilterSetInput;
    pBahrsFilterSetPressureInput = NBahrsFilterApi::NBahrsV2::BahrsFilterSetInput;
    pBahrsFilterPrepareInputs = NBahrsFilterApi::NBahrsV2::BahrsFilterPrepareInputs;
    pBahrsFilterStep = NBahrsFilterApi::NBahrsV2::BahrsFilterStep;
    pBahrsFilterCompleteEpoch = NBahrsFilterApi::NBahrsV2::BahrsFilterCompleteEpoch;
    pBahrsFilterGetOutput = NBahrsFilterApi::NBahrsV2::BahrsFilterGetOutput;
    pBahrsFilterGetCount = NBahrsFilterApi::NBahrsV2::GetBahrsFilterCount;

    pMagneticHeadingFilterSetInput = NMagneticHeadingFilterApi::NBahrsV2::MagneticHeadingFilterSetInput;
    pMagneticHeadingFilterPrepareInputs = NMagneticHeadingFilterApi::NBahrsV2::MagneticHeadingFilterPrepareInputs;
    pMagneticHeadingFilterStep = NMagneticHeadingFilterApi::NBahrsV2::MagneticHeadingFilterStep;
    pMagneticHeadingFilterGetOutput = NMagneticHeadingFilterApi::NBahrsV2::MagneticHeadingFilterGetOutput;
    pMagneticHeadingFilterGetCount = NMagneticHeadingFilterApi::NBahrsV2::GetMagneticHeadingFilterCount;
    pMagneticHeadingMonitorRun = NMagneticHeadingMonitorApi::NBahrsV2::MagneticHeadingMonitorRun;
    pMagneticHeadingMonitorWriteDebugOutput = NMagneticHeadingMonitorApi::NBahrsV2::MagneticHeadingMonitorWriteDebugOutput;
  }
  else if (3 == iBahrsVersion)
  {
    pBahrsFilterSetImuInput = NBahrsFilterApi::NBahrsV3::BahrsFilterSetInput;
    pBahrsFilterSetPressureInput = NBahrsFilterApi::NBahrsV3::BahrsFilterSetInput;
    pBahrsFilterPrepareInputs = NBahrsFilterApi::NBahrsV3::BahrsFilterPrepareInputs;
    pBahrsFilterStep = NBahrsFilterApi::NBahrsV3::BahrsFilterStep;
    pBahrsFilterCompleteEpoch = NBahrsFilterApi::NBahrsV3::BahrsFilterCompleteEpoch;
    pBahrsFilterGetOutput = NBahrsFilterApi::NBahrsV3::BahrsFilterGetOutput;
    pBahrsFilterGetCount = NBahrsFilterApi::NBahrsV3::GetBahrsFilterCount;

    pMagneticHeadingFilterSetInput = NMagneticHeadingFilterApi::NBahrsV3::MagneticHeadingFilterSetInput;
    pMagneticHeadingFilterPrepareInputs = NMagneticHeadingFilterApi::NBahrsV3::MagneticHeadingFilterPrepareInputs;
    pMagneticHeadingFilterStep = NMagneticHeadingFilterApi::NBahrsV3::MagneticHeadingFilterStep;
    pMagneticHeadingFilterGetOutput = NMagneticHeadingFilterApi::NBahrsV3::MagneticHeadingFilterGetOutput;
    pMagneticHeadingFilterGetCount = NMagneticHeadingFilterApi::NBahrsV3::GetMagneticHeadingFilterCount;
    pMagneticHeadingMonitorRun = NMagneticHeadingMonitorApi::NBahrsV3::MagneticHeadingMonitorRun;
    pMagneticHeadingMonitorWriteDebugOutput = NMagneticHeadingMonitorApi::NBahrsV3::MagneticHeadingMonitorWriteDebugOutput;
  }
  else
  {
    assert(false);
  }
}

uint32_t getFilterIndexFromImuId(NFusionLibCommon::ESensorId eImuId, int iBahrsVersion)
{
  uint32_t uFilterIndex{ 0U };

  if (2 == iBahrsVersion)
  {
    switch (eImuId)
    {
    case NFusionLibCommon::ESensorId::eScha63T:
      uFilterIndex = 0U;
      break;
    case NFusionLibCommon::ESensorId::eIcm20789Imu1:
      uFilterIndex = 1U;
      break;
    case NFusionLibCommon::ESensorId::eIcm20789Imu2:
      uFilterIndex = 2U;
      break;
    default:
      assert(false);
      break;
    }
  }
  else if (3 == iBahrsVersion)
  {
    switch (eImuId)
    {
    case NFusionLibCommon::ESensorId::eScha63T:
      uFilterIndex = 0U;
      break;
    case NFusionLibCommon::ESensorId::eBmi270:
      uFilterIndex = 1U;
      break;
    case NFusionLibCommon::ESensorId::eAsm330:
      uFilterIndex = 2U;
      break;
    default:
      assert(false);
      break;
    }
  }
  else
  {
    assert(false);
  }

  return uFilterIndex;
}

void task5Ms(int iBahrsVersion)
{
  static uint32_t uCounter{ 0U };

  {
    // Run IMU monitor at 200Hz
    runImuMonitor(iBahrsVersion);
  }

  if (uCounter % 8U == 0U)
  {
    // Run barometer monitor at 25Hz
    auto oSafePressureData = runBarometerMonitor(iBahrsVersion);

    NFusionLibCommon::SBarometerData oPressureMeasurement1;
    NFusionLibCommon::SBarometerData oPressureMeasurement2;
    NFusionLibCommon::SBarometerData oPressureMeasurement3;

    if (2 == iBahrsVersion)
    {
      oPressureMeasurement1 = soBaroMonitorInputBahrsV2.Get(NFusionLibCommon::ESensorId::eBmp384);
      oPressureMeasurement2 = soBaroMonitorInputBahrsV2.Get(NFusionLibCommon::ESensorId::eIcm20789Baro1);
      oPressureMeasurement3 = soBaroMonitorInputBahrsV2.Get(NFusionLibCommon::ESensorId::eIcm20789Baro2);
      soBaroMonitorInputBahrsV2 = NBaroMonitorApi::CRedundantInputDataBahrsV2(); // Reset for the next epoch
    }
    else if (3 == iBahrsVersion)
    {
      oPressureMeasurement1 = soBaroMonitorInputBahrsV3.Get(NFusionLibCommon::ESensorId::eIcp20100);
      oPressureMeasurement2 = soBaroMonitorInputBahrsV3.Get(NFusionLibCommon::ESensorId::eBmp384);
      oPressureMeasurement3 = soBaroMonitorInputBahrsV3.Get(NFusionLibCommon::ESensorId::eLps22);
      soBaroMonitorInputBahrsV3 = NBaroMonitorApi::CRedundantInputDataBahrsV3(); // Reset for the next epoch
    }
    else
    {
      assert(false);
    }

    const std::array<const NFusionLibCommon::SBarometerData*, 3U> koPressureMeasurements{ &oPressureMeasurement1, &oPressureMeasurement2, &oPressureMeasurement3 };

    assert(pBahrsFilterGetCount() == koPressureMeasurements.size());

    for (uint32_t uFilterIndex = 0U; uFilterIndex < pBahrsFilterGetCount(); ++uFilterIndex)
    {
      if (koPressureMeasurements[uFilterIndex]->bValid_)
      {
        if (checkPressureSignals(koPressureMeasurements[uFilterIndex]->eSensorId_, oSafePressureData))
        {
          pBahrsFilterSetPressureInput(*koPressureMeasurements[uFilterIndex], uFilterIndex);
        }
      }
    }
  }

  if (uCounter % 2 == 0)
  {
    using NFusionLibCommon::ESensorId;

    NAttitudeMonitorApi::CRedundantInputData oAttitudeMonitorInput;
    NVerticalChannelMonitorApi::CRedundantInputData oVerticalChannelMonitorInput;
    std::array<ESensorId, 3> oFilterIds{ ESensorId::eBahrsFilter1, ESensorId::eBahrsFilter2, ESensorId::eBahrsFilter3 };

    // Run all filters at 100Hz
    for (uint32_t uFilterIndex = 0U; uFilterIndex < pBahrsFilterGetCount(); ++uFilterIndex)
    {
      pBahrsFilterPrepareInputs(uFilterIndex);
      pBahrsFilterStep(suCurrentTimestampUs, uFilterIndex);
      pBahrsFilterCompleteEpoch(uFilterIndex);

      auto oOutput = pBahrsFilterGetOutput(uFilterIndex);
      soBahrsFilterWriters[uFilterIndex].Write(oOutput);

      // Pass filter output to dedicated monitors
      if ((oOutput.eFilterMode_ == CClosedLoopErrorStateKfApi::EFilterModes::RUNNING) ||
          (oOutput.eFilterMode_ == CClosedLoopErrorStateKfApi::EFilterModes::IDLE))
      {
        NAttitudeMonitorApi::CRedundantInputData::DataType oAttitudeData;

        float fRoll, fPitch, fYaw;
        NNavigationUtilities::EulerFromQuaternion(oOutput.oState_.oQuaternionBodyToNed_, fRoll, fPitch, fYaw);

        oAttitudeData.uTimestampUs_ = oOutput.uTimestampUs_;
        oAttitudeData.eSensorId_ = oFilterIds[uFilterIndex];
        oAttitudeData.fRoll_ = fRoll;
        oAttitudeData.fPitch_ = fPitch;
        oAttitudeData.bValid_ = true;

        oAttitudeMonitorInput.Set(oAttitudeData);

        NVerticalChannelMonitorApi::CRedundantInputData::DataType oVerticalChannelData;

        oVerticalChannelData.uTimestampUs_ = oOutput.uTimestampUs_;
        oVerticalChannelData.eSensorId_ = oFilterIds[uFilterIndex];
        oVerticalChannelData.fHeight_ = oOutput.oState_.fHeight_;
        oVerticalChannelData.fVelocityDown_ = oOutput.oState_.fVelocityDown_;
        oVerticalChannelData.bValid_ = true;

        oVerticalChannelMonitorInput.Set(oVerticalChannelData);
      }

    }
    auto oAttitudeMonitorOutput = NAttitudeMonitorApi::AttitudeMonitorRun(oAttitudeMonitorInput);
    NVerticalChannelMonitorApi::VerticalChannelMonitorRun(oVerticalChannelMonitorInput);

    using EAttitudeSignals = NAttitudeMonitorApi::SArrayLabeledByAttitudeSignals::EnumType;
    const auto& korRollSignal = oAttitudeMonitorOutput.GetSignal(EAttitudeSignals::eRoll);
    const auto& korPitchSignal = oAttitudeMonitorOutput.GetSignal(EAttitudeSignals::ePitch);

    if (korRollSignal.bValid_ && korPitchSignal.bValid_)
    {
      const bool kbRollPitchFromSameKnownSource =
        (korRollSignal.eSensorId_ != NFusionLibCommon::ESensorId::eUnknown) &&
        (korRollSignal.eSensorId_ == korPitchSignal.eSensorId_);

      if (kbRollPitchFromSameKnownSource && isAttitudeDataSafe(korRollSignal.eSensorId_, oAttitudeMonitorOutput))
      {
        for (uint32_t uMagFilterIndex = 0U; uMagFilterIndex < pMagneticHeadingFilterGetCount(); ++uMagFilterIndex)
        {
          pMagneticHeadingFilterSetInput(korRollSignal.uTimestampUs_, korRollSignal.fSignal_, korPitchSignal.fSignal_, uMagFilterIndex);
        }
      }
    }

    NAttitudeMonitorApi::AttitudeMonitorWriteDebugOutput();
    NVerticalChannelMonitorApi::VerticalChannelMonitorWriteDebugOutput();
  }

  if (uCounter % skuMagneticHeadingMonitorTaskDivider == 0U)
  {
    auto oMagneticHeadingMonitorInput = buildMagneticHeadingMonitorInput(suLastMagneticHeadingMonitorEpochUs);

    pMagneticHeadingMonitorRun(oMagneticHeadingMonitorInput);
    pMagneticHeadingMonitorWriteDebugOutput();
    suLastMagneticHeadingMonitorEpochUs = suCurrentTimestampUs;
  }

  ++uCounter;
}

void handleImuDataEvent(const NFusionLibCommon::SImuMeasurement& korImuMeasurement, int iBahrsVersion)
{
  if (korImuMeasurement.bValid_)
  {
    setImuMonitorInput(korImuMeasurement, iBahrsVersion);
    pBahrsFilterSetImuInput(korImuMeasurement, getFilterIndexFromImuId(korImuMeasurement.eSensorId_, iBahrsVersion));
  }
}

void handleBarometerDataEvent(const NFusionLibCommon::SBarometerData& korPressureMeasurement, int iBahrsVersion)
{
  if (korPressureMeasurement.bValid_)
  {
    setBarometerMonitorInput(korPressureMeasurement, iBahrsVersion);
  }
}

void setImuMonitorInput(const NFusionLibCommon::SImuMeasurement& korImuMeasurement, int iBahrsVersion)
{
  if (2 == iBahrsVersion)
  {
    soMonitorInputBahrsV2.Set(korImuMeasurement);
  }
  else if (3 == iBahrsVersion)
  {
    soMonitorInputBahrsV3.Set(korImuMeasurement);
  }
  else
  {
    assert(false);
  }
}

void runImuMonitor(int iBahrsVersion)
{
  if (2 == iBahrsVersion)
  {
    NImuMonitorApi::ImuMonitorRun(soMonitorInputBahrsV2);
    NImuMonitorApi::ImuMonitorWriteDebugOutputBahrsV2();
    soMonitorInputBahrsV2 = NImuMonitorApi::CRedundantInputDataBahrsV2{}; // Reset for the next epoch
  }
  else if (3 == iBahrsVersion)
  {
    NImuMonitorApi::ImuMonitorRun(soMonitorInputBahrsV3);
    NImuMonitorApi::ImuMonitorWriteDebugOutputBahrsV3();
    soMonitorInputBahrsV3 = NImuMonitorApi::CRedundantInputDataBahrsV3{}; // Reset for the next epoch
  }
  else
  {
    assert(false);
  }
}

void setBarometerMonitorInput(const NFusionLibCommon::SBarometerData& korPressureMeasurement, int iBahrsVersion)
{
  if (2 == iBahrsVersion)
  {
    soBaroMonitorInputBahrsV2.Set(korPressureMeasurement);
  }
  else if (3 == iBahrsVersion)
  {
    soBaroMonitorInputBahrsV3.Set(korPressureMeasurement);
  }
  else
  {
    assert(false);
  }
}

NBaroMonitorApi::COutputData runBarometerMonitor(int iBahrsVersion)
{
  NBaroMonitorApi::COutputData oSafePressureData;
  
  if (2 == iBahrsVersion)
  {
    oSafePressureData = NBaroMonitorApi::BarometerMonitorRun(soBaroMonitorInputBahrsV2);
#ifdef _MSC_VER
    NBaroMonitorApi::BarometerMonitorWriteDebugOutputBahrsV2();
#endif // _MSC_VER
  }
  else if (3 == iBahrsVersion)
  {
    oSafePressureData = NBaroMonitorApi::BarometerMonitorRun(soBaroMonitorInputBahrsV3);
#ifdef _MSC_VER
    NBaroMonitorApi::BarometerMonitorWriteDebugOutputBahrsV3();
#endif // _MSC_VER
  }
  else
  {
    assert(false);
  }
  
  return oSafePressureData;
}

} // namespace

int main(int argc, char* argv[])
{
  if (argc != 3)
  {
    std::cout << "Wrong cmd arguments. Please specify:\n"
      " 1) input file\n"
      " 2) BAHRS hardware version to simulate (2 or 3)\n"
      "\n"
      "Output files are fixed:\n"
      " - bahrs_sys_sim_bahrs_filter_1_out.csv .. bahrs_sys_sim_bahrs_filter_3_out.csv\n"
      " - magnetic_heading_filter_1_out.csv .. magnetic_heading_filter_3_out.csv\n"
      << std::endl;
    return 1;
  }

  int iBahrsVersion;

  if (!cmdArgToInt(argv[2], iBahrsVersion))
  {
    return 1;
  }

  if ((2 != iBahrsVersion) && (3 != iBahrsVersion))
  {
    std::cerr << "Unsupported BAHRS hardware version: " << iBahrsVersion << ". Expected 2 or 3." << std::endl;
    return 1;
  }

  for (auto& orWriter : soBahrsFilterWriters)
  {
    if (false == orWriter.IsOpen())
    {
      return 1;
    }
  }

  for (auto& orWriter : soMagneticHeadingFilterWriters)
  {
    if (false == orWriter.IsOpen())
    {
      return 1;
    }
  }

  CInputReader oInputReader(argv[1]);
  const int kiBahrsVersion = iBahrsVersion;
  NFusionLibCommon::SMagnetometerData oMagnetometerData;
  NFusionLibCommon::SImuMeasurement oImuMeasurement;
  NFusionLibCommon::SBarometerData oPressureMeasurement;
  NFusionLibCommon::SMeasurementBase* opLatestMeasurement{ nullptr };
  uint64_t uLatestReceivedTimestampUs{ 0U };
  const uint64_t kuTaskPeriodUs{ 5000U };

  initFilterApiForHardwareVersion(kiBahrsVersion);

  using NFusionLibCommon::ESensorId;

  while (false == oInputReader.Eof())
  {
    ESensorId eMsgType{ ESensorId::eUnknown };

    // Get sensor message
    if (true == oInputReader.ReadNextLine(eMsgType))
    {
      if (NFusionLibCommon::isInertialSensor(eMsgType))
      {
        oImuMeasurement = oInputReader.GetLatestImuData();
        opLatestMeasurement = &oImuMeasurement;
      }
      else if (NFusionLibCommon::isPressureSensor(eMsgType))
      {
        oPressureMeasurement = oInputReader.GetLatestPressureData();
        opLatestMeasurement = &oPressureMeasurement;
      }
      else if (NFusionLibCommon::isMagneticSensor(eMsgType))
      {
        oMagnetometerData = oInputReader.GetLatestMagnetometerData();
        opLatestMeasurement = &oMagnetometerData;
      }
      else
      {
        // Do nothing
      }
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
        task5Ms(kiBahrsVersion);
        suCurrentTimestampUs += kuTaskPeriodUs;
      }

      //
      // Do event driven actions
      //

      if (NFusionLibCommon::isInertialSensor(eMsgType))
      {
        handleImuDataEvent(oImuMeasurement, kiBahrsVersion);
      }
      else if (NFusionLibCommon::isPressureSensor(eMsgType))
      {
        handleBarometerDataEvent(oPressureMeasurement, kiBahrsVersion);
      }
      else if (NFusionLibCommon::isMagneticSensor(eMsgType))
      {
        // Determine which magnetic heading filter to use based on sensor ID and BAHRS version
        uint32_t uMagneticFilterIndex = 0U;
        bool bProcessMagnetometer = false;

        if (2 == kiBahrsVersion)
        {
          switch (oMagnetometerData.eSensorId_)
          {
          case NFusionLibCommon::ESensorId::eMmc5983:
            uMagneticFilterIndex = 0U;
            bProcessMagnetometer = true;
            break;
          case NFusionLibCommon::ESensorId::eBmm150X1:
            uMagneticFilterIndex = 1U;
            bProcessMagnetometer = true;
            break;
          case NFusionLibCommon::ESensorId::eBmm150X2:
            uMagneticFilterIndex = 2U;
            bProcessMagnetometer = true;
            break;
          default:
            bProcessMagnetometer = false;
            break;
          }
        }
        else if (3 == kiBahrsVersion)
        {
          switch (oMagnetometerData.eSensorId_)
          {
          case NFusionLibCommon::ESensorId::eMmc5983:
            uMagneticFilterIndex = 0U;
            bProcessMagnetometer = true;
            break;
          case NFusionLibCommon::ESensorId::eBmm350:
            uMagneticFilterIndex = 1U;
            bProcessMagnetometer = true;
            break;
          case NFusionLibCommon::ESensorId::eLis3Mdl:
            uMagneticFilterIndex = 2U;
            bProcessMagnetometer = true;
            break;
          default:
            bProcessMagnetometer = false;
            break;
          }
        }

        if (bProcessMagnetometer)
        {
          pMagneticHeadingFilterPrepareInputs(uMagneticFilterIndex);
          pMagneticHeadingFilterStep(oMagnetometerData.uTimestampUs_, oMagnetometerData, uMagneticFilterIndex);

          soMagneticHeadingFilterWriters[uMagneticFilterIndex].Write(pMagneticHeadingFilterGetOutput(uMagneticFilterIndex));
        }
      }
      else
      {
        // Do nothing
      }
    }
  }

  return 0;
}

