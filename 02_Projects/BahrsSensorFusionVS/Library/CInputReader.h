/// @file CInputReader.h
/// @brief Reader for sensor input CSV files.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_INPUT_READER_H
#define C_INPUT_READER_H

#include <fstream>
#include <string>
#include <iostream>
#include "BahrsFilterApi.h"
#include "MeasurementStructs.h"


using namespace std;

class CInputReader
{
public:
  CInputReader() = delete;
  CInputReader(const string& oFileName);
  ~CInputReader();

  bool ReadNextLine(NFusionLibCommon::ESensorId& eMessageType);
  bool Eof();
  const NFusionLibCommon::SImuMeasurement& GetLatestImuData();
  const NFusionLibCommon::SBarometerData& GetLatestPressureData();
  const NFusionLibCommon::SMagnetometerData& GetLatestMagnetometerData();

protected:

private:
  bool readTimestamp(istringstream& oLineStream, uint64_t& urTimestampUs);
  bool readMessageType(istringstream& oLineStream, NFusionLibCommon::ESensorId& erMessageType);
  bool readImuData(istringstream& oLineStream, uint64_t uTimestampUs);
  bool readPressureData(istringstream& oLineStream, uint64_t uTimestampUs);
  bool readMagnetometerData(istringstream& oLineStream, uint64_t uTimestampUs);

  ifstream oInputFile_;
  NFusionLibCommon::SImuMeasurement oLatestImuData_;
  NFusionLibCommon::SBarometerData oLatestPressureData_;
  NFusionLibCommon::SMagnetometerData oLatestMagnetometerData_;
  NFusionLibCommon::ESensorId eLatestMessageType_;

  static constexpr char kcDelimeter_ { ';' };
};

#endif // C_INPUT_READER_H
