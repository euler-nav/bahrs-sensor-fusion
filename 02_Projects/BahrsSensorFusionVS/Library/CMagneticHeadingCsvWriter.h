/// @file CMagneticHeadingCsvWriter.h
/// @brief CSV writer for magnetic heading filter output.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_MAGNETIC_HEADING_CSV_WRITER_H
#define C_MAGNETIC_HEADING_CSV_WRITER_H

#include "CCsvWriter.h"
#include "MagneticHeadingFilterApi.h"

class CMagneticHeadingCsvWriter : public CCsvWriter
{
public:
  CMagneticHeadingCsvWriter() = delete;
  CMagneticHeadingCsvWriter(const string& korFilename);

  void Write(const NMagneticHeadingFilterApi::SOutputData& korOutput);

protected:

private:
  static const vector<string> koColumnNames_;

};

#endif // C_MAGNETIC_HEADING_CSV_WRITER_H
