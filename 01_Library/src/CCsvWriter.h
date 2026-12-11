/// @file CCsvWriter.h
/// @brief Base class for writing CSV files.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_CSV_WRITER_H
#define C_CSV_WRITER_H

// Desktop-only helper backing the monitors' debug output; compiled out on embedded targets.
#ifdef _MSC_VER

#include <fstream>
#include <string>
#include <vector>

using namespace std;

class CCsvWriter
{
public:
  CCsvWriter() = delete;
  CCsvWriter(const string& korFilename, const vector<string>& korColumnNames);
  ~CCsvWriter();

  bool IsOpen();

protected:
  ofstream oFile_;

private:

};

#endif // _MSC_VER

#endif // C_CSV_WRITER_H
