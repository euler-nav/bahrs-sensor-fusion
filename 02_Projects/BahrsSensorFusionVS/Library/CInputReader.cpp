/// @file CInputReader.cpp
/// @brief Reader for sensor input CSV files.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CInputReader.h"
#include <sstream>

CInputReader::CInputReader(const string& oFileName)
{
  oInputFile_.open(oFileName);

  if (false == oInputFile_.is_open())
  {
    cout << endl << "### Failed to open input file " << oFileName << " !!!";
  }
}

CInputReader::~CInputReader()
{
  if (true == oInputFile_.is_open())
  {
    oInputFile_.close();
  }
}

bool CInputReader::ReadNextLine(NFusionLibCommon::ESensorId& eMessageType)
{
  bool bStatus = true;

  using NFusionLibCommon::ESensorId;

  ESensorId eMsgType {ESensorId::eUnknown};

  eMessageType = ESensorId::eUnknown;

  if (false == oInputFile_.is_open())
  {
    bStatus = false;
  }
  else
  {
    string oLine;

    if (false == getline(oInputFile_, oLine).good())
    {
      bStatus = false;
    }

    if (true == bStatus)
    {
      istringstream oLineStream(oLine);
      uint64_t uTimestampUs;

      bStatus = readTimestamp(oLineStream, uTimestampUs);

      if (true == bStatus)
      {
        bStatus = readMessageType(oLineStream, eMsgType);
      }

      if (true == bStatus)
      {
        if (isInertialSensor(eMsgType))
        {
          bStatus = readImuData(oLineStream, uTimestampUs);
        }
        else if (isPressureSensor(eMsgType))
        {
          bStatus = readPressureData(oLineStream, uTimestampUs);
        }
        else if (isMagneticSensor(eMsgType))
        {
          bStatus = readMagnetometerData(oLineStream, uTimestampUs);
        }
        else
        {
          // Do nothing
        }
      }
    }
  }

  if (true == bStatus)
  {
    eMessageType = eMsgType;
  }

  return bStatus;
}

bool CInputReader::Eof()
{
  return oInputFile_.eof();
}

const NFusionLibCommon::SImuMeasurement& CInputReader::GetLatestImuData()
{
  return oLatestImuData_;
}

const NFusionLibCommon::SBarometerData& CInputReader::GetLatestPressureData()
{
  return oLatestPressureData_;
}

const NFusionLibCommon::SMagnetometerData& CInputReader::GetLatestMagnetometerData()
{
  return oLatestMagnetometerData_;
}

bool CInputReader::readTimestamp(istringstream& oLineStream, uint64_t& urTimestampUs)
{
  bool bStatus = true;
  string oCell;

  if (false == getline(oLineStream, oCell, kcDelimeter_).good())
  {
    bStatus = false;
  }
  else
  {
    try
    {
      urTimestampUs = static_cast<uint64_t>(stoll(oCell.c_str()));
    }
    catch (...)
    {
      bStatus = false;
    }
  }

  return bStatus;
}

bool CInputReader::readMessageType(istringstream& oLineStream, NFusionLibCommon::ESensorId& erMessageType)
{
  bool bStatus = true;
  string oCell;

  if (false == getline(oLineStream, oCell, kcDelimeter_).good())
  {
    bStatus = false;
  }
  else
  {
    try
    {
      erMessageType = static_cast<NFusionLibCommon::ESensorId>(stoi(oCell.c_str()));
      eLatestMessageType_ = erMessageType;
    }
    catch (...)
    {
      bStatus = false;
    }
  }

  return bStatus;
}

bool CInputReader::readImuData(istringstream& oLineStream, uint64_t uTimestampUs)
{
  bool bStatus = true;
  std::array<float, 6> oSignals;

  try
  {
    string oCell;

    for (float& frSignal : oSignals)
    {
      if (false == getline(oLineStream, oCell, kcDelimeter_).good())
      {
        bStatus = false;
        break;
      }
      else
      {
        frSignal = stof(oCell.c_str());
      }
    }
  }
  catch (...)
  {
    bStatus = false;
  }

  if (true == bStatus)
  {
    oLatestImuData_.fSpecificForceX_ = oSignals[0];
    oLatestImuData_.fSpecificForceY_ = oSignals[1];
    oLatestImuData_.fSpecificForceZ_ = oSignals[2];
    oLatestImuData_.fAngularRateX_ = oSignals[3];
    oLatestImuData_.fAngularRateY_ = oSignals[4];
    oLatestImuData_.fAngularRateZ_ = oSignals[5];
    oLatestImuData_.uTimestampUs_ = uTimestampUs;
    oLatestImuData_.bValid_ = true;
    oLatestImuData_.eSensorId_ = eLatestMessageType_;
  }

  return bStatus;
}

bool CInputReader::readPressureData(istringstream& oLineStream, uint64_t uTimestampUs)
{
  bool bStatus = true;
  float fSignal = 0.0F;

  try
  {
    string oCell;

    if (false == getline(oLineStream, oCell, kcDelimeter_).good())
    {
      bStatus = false;
    }
    else
    {
      fSignal = stof(oCell.c_str());
    }
  }
  catch (...)
  {
    bStatus = false;
  }

  if (true == bStatus)
  {
    oLatestPressureData_.bValid_ = true;
    oLatestPressureData_.eSensorId_ = eLatestMessageType_;
    oLatestPressureData_.fPressure_ = fSignal;
    oLatestPressureData_.uTimestampUs_ = uTimestampUs;
  }

  return bStatus;
}

bool CInputReader::readMagnetometerData(istringstream& oLineStream, uint64_t uTimestampUs)
{
  bool bStatus = true;
  std::array<float, 3> oSignals;

  try
  {
    string oCell;

    for (float& frSignal : oSignals)
    {
      if (false == getline(oLineStream, oCell, kcDelimeter_).good())
      {
        bStatus = false;
        break;
      }
      else
      {
        frSignal = stof(oCell.c_str());
      }
    }
  }
  catch (...)
  {
    bStatus = false;
  }

  if (true == bStatus)
  {
    oLatestMagnetometerData_.oInductionVectorInGauss_[0] = oSignals[0];
    oLatestMagnetometerData_.oInductionVectorInGauss_[1] = oSignals[1];
    oLatestMagnetometerData_.oInductionVectorInGauss_[2] = oSignals[2];
    oLatestMagnetometerData_.eSensorId_ = eLatestMessageType_;
    oLatestMagnetometerData_.uTimestampUs_ = uTimestampUs;
    oLatestMagnetometerData_.bValid_ = true;
  }

  return bStatus;
}
