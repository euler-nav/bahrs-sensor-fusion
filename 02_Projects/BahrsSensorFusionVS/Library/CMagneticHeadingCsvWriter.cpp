/// @file CMagneticHeadingCsvWriter.cpp
/// @brief CSV writer for magnetic heading filter output.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CMagneticHeadingCsvWriter.h"


const vector<string> CMagneticHeadingCsvWriter::koColumnNames_{ "Time, [us]",
                                                                "Valid",
                                                                "Magnetic Heading, [rad]" };

CMagneticHeadingCsvWriter::CMagneticHeadingCsvWriter(const string& korFilename) : CCsvWriter(korFilename, koColumnNames_)
{
}

void CMagneticHeadingCsvWriter::Write(const NMagneticHeadingFilterApi::SOutputData& korOutput)
{
  oFile_ << (korOutput.bValid_ ? 1 : 0) << ';';
  oFile_ << korOutput.uTimestampUs_ << ';';
  oFile_ << korOutput.fMagneticHeading_ << ';';

  oFile_ << endl;
}