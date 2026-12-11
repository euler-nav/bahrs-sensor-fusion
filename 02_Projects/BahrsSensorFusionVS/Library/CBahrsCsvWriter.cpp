/// @file CBahrsCsvWriter.cpp
/// @brief CSV writer for BAHRS filter output.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CBahrsCsvWriter.h"


CBahrsCsvWriter::CBahrsCsvWriter(const string& korFilename) : CCsvWriter(korFilename, columnNames())
{
}

void CBahrsCsvWriter::Write(const NBahrsFilterApi::SOutputData& korOutput)
{
  oFile_ << korOutput.uTimestampUs_ << ';';
  oFile_ << static_cast<int>(korOutput.eFilterMode_) << ';';

  oFile_ << korOutput.oState_.fHeight_ << ';';
  oFile_ << korOutput.oState_.fVelocityDown_ << ';';
  oFile_ << korOutput.oState_.oQuaternionBodyToNed_.W() << ';';
  oFile_ << korOutput.oState_.oQuaternionBodyToNed_.X() << ';';
  oFile_ << korOutput.oState_.oQuaternionBodyToNed_.Y() << ';';
  oFile_ << korOutput.oState_.oQuaternionBodyToNed_.Z() << ';';
  oFile_ << korOutput.oState_.oAccelerometerBias_(0) << ';';
  oFile_ << korOutput.oState_.oAccelerometerBias_(1) << ';';
  oFile_ << korOutput.oState_.oAccelerometerBias_(2) << ';';
  oFile_ << korOutput.oState_.oGyroscopeBias_(0) << ';';
  oFile_ << korOutput.oState_.oGyroscopeBias_(1) << ';';
  oFile_ << korOutput.oState_.oGyroscopeBias_(2) << ';';
  oFile_ << korOutput.oState_.oAccelerometerScaleFactor_(0) << ';';
  oFile_ << korOutput.oState_.oAccelerometerScaleFactor_(1) << ';';
  oFile_ << korOutput.oState_.oAccelerometerScaleFactor_(2) << ';';
  oFile_ << korOutput.oState_.oGyroscopeScaleFactor_(0) << ';';
  oFile_ << korOutput.oState_.oGyroscopeScaleFactor_(1) << ';';
  oFile_ << korOutput.oState_.oGyroscopeScaleFactor_(2) << ';';
  oFile_ << korOutput.oState_.oAccelerationNed_(0) << ';';
  oFile_ << korOutput.oState_.oAccelerationNed_(1) << ';';
  oFile_ << korOutput.oState_.oAccelerationNed_(2) << ';';

  oFile_ << korOutput.oStateStd_.fHeight_ << ';';
  oFile_ << korOutput.oStateStd_.fVelocityDown_ << ';';
  oFile_ << korOutput.oStateStd_.oAttitude_(0) << ';';
  oFile_ << korOutput.oStateStd_.oAttitude_(1) << ';';
  oFile_ << korOutput.oStateStd_.oAttitude_(2) << ';';
  oFile_ << korOutput.oStateStd_.oAccelerometerBias_(0) << ';';
  oFile_ << korOutput.oStateStd_.oAccelerometerBias_(1) << ';';
  oFile_ << korOutput.oStateStd_.oAccelerometerBias_(2) << ';';
  oFile_ << korOutput.oStateStd_.oGyroscopeBias_(0) << ';';
  oFile_ << korOutput.oStateStd_.oGyroscopeBias_(1) << ';';
  oFile_ << korOutput.oStateStd_.oGyroscopeBias_(2) << ';';
  oFile_ << korOutput.oStateStd_.oAccelerometerScaleFactor_(0) << ';';
  oFile_ << korOutput.oStateStd_.oAccelerometerScaleFactor_(1) << ';';
  oFile_ << korOutput.oStateStd_.oAccelerometerScaleFactor_(2) << ';';
  oFile_ << korOutput.oStateStd_.oGyroscopeScaleFactor_(0) << ';';
  oFile_ << korOutput.oStateStd_.oGyroscopeScaleFactor_(1) << ';';
  oFile_ << korOutput.oStateStd_.oGyroscopeScaleFactor_(2) << ';';
  oFile_ << korOutput.oStateStd_.oAccelerationNed_(0) << ';';
  oFile_ << korOutput.oStateStd_.oAccelerationNed_(1) << ';';
  oFile_ << korOutput.oStateStd_.oAccelerationNed_(2) << ';';

  oFile_ << endl;
}
