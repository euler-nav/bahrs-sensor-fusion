/// @file CBahrsCsvWriter.h
/// @brief CSV writer for BAHRS filter output.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_BAHRS_CSV_WRITER_H
#define C_BAHRS_CSV_WRITER_H

#include "CCsvWriter.h"
#include "BahrsFilterApi.h"

class CBahrsCsvWriter : public CCsvWriter
{
public:
  CBahrsCsvWriter() = delete;
  CBahrsCsvWriter(const string& korFilename);

  void Write(const NBahrsFilterApi::SOutputData& korOutput);

protected:

private:
  static vector<string> columnNames()
  {
    return vector<string> { "Time, [us]",
                            "Filter Mode",
                            "Height, [m]",
                            "Velocity Down, [m/s]",
                            "Quat Ned To Body W",
                            "Quat Ned To Body X",
                            "Quat Ned To Body Y",
                            "Quat Ned To Body Z",
                            "Accel Bias X, [m/s^2]",
                            "Accel Bias Y, [m/s^2]",
                            "Accel Bias Z, [m/s^2]",
                            "Gyro Bias X, [rad/s]",
                            "Gyro Bias Y, [rad/s]",
                            "Gyro Bias Z, [rad/s]",
                            "Accel Scale Factor X, [-]",
                            "Accel Scale Factor Y, [-]",
                            "Accel Scale Factor Z, [-]",
                            "Gyro Scale Factor X, [-]",
                            "Gyro Scale Factor Y, [-]",
                            "Gyro Scale Factor Z, [-]",
                            "Acceleration N, [m/s^2]",
                            "Acceleration E, [m/s^2]",
                            "Acceleration D, [m/s^2]",

                            "Height Std, [m]",
                            "Velocity Down Std, [m/s]",
                            "Attitude Std 1, [rad]",
                            "Attitude Std 2, [rad]",
                            "Attitude Std 3, [rad]",
                            "Accel Bias Std X, [m/s^2]",
                            "Accel Bias Std Y, [m/s^2]",
                            "Accel Bias Std Z, [m/s^2]",
                            "Gyro Bias Std X, [rad/s]",
                            "Gyro Bias Std Y, [rad/s]",
                            "Gyro Bias Std Z, [rad/s]",
                            "Accel Scale Factor Std X, [-]",
                            "Accel Scale Factor Std Y, [-]", 
                            "Accel Scale Factor Std Z, [-]",
                            "Gyro Scale Factor Std X, [-]",
                            "Gyro Scale Factor Std Y, [-]",
                            "Gyro Scale Factor Std Z, [-]",
                            "Acceleration Std N, [m/s^2]",
                            "Acceleration Std E, [m/s^2]",
                            "Acceleration Std D, [m/s^2]"};
  }

};

#endif // C_BAHRS_CSV_WRITER_H
