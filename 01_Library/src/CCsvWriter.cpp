/// @file CCsvWriter.cpp
/// @brief Base class for writing CSV files.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CCsvWriter.h"

#ifdef _MSC_VER

#include <iostream>

CCsvWriter::CCsvWriter(const string& korFilename, const vector<string>& korColumnNames)
{
  oFile_.open(korFilename, ios_base::out | ios_base::trunc);

  if (true == oFile_.is_open())
  {
    for (const auto& korColumnName : korColumnNames)
    {
      oFile_ << korColumnName << ';';
    }

    oFile_ << endl;
  }
  else
  {
    cout << endl << "Failed to open " << korFilename << " for writing. Error!!!" << endl;
  }
}

CCsvWriter::~CCsvWriter()
{
  if (true == oFile_.is_open())
  {
    oFile_.close();
  }
}

bool CCsvWriter::IsOpen()
{
  return oFile_.is_open();
}

#endif // _MSC_VER
