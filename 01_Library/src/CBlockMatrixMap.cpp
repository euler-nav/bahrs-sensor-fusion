/// @file CBlockMatrixMap.cpp
/// @brief Implementation of the block matrix map class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CBlockMatrixMap.h"
#include <assert.h>

CBlockMatrixMap::CBlockMatrixMap(std::initializer_list<int> oBlockStartRowIndices,
                                 std::initializer_list<int> oBlockStartColumnIndices,
                                 std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap) :
  iBlockStartRowIndexCount_(static_cast<int>(oBlockStartRowIndices.size())),
  iBlockStartColumnIndexCount_(static_cast<int>(oBlockStartColumnIndices.size()))
{
  // Check consistency of the provided indices
  assert(iBlockStartRowIndexCount_ > 0);
  assert(iBlockStartColumnIndexCount_ > 0);
  assert(iBlockStartRowIndexCount_ <= skiMaxBlockCount_);
  assert(iBlockStartColumnIndexCount_ <= skiMaxBlockCount_);

  int iPrevious = 0;
  bool bFirst = true;

  for (int iElement : oBlockStartRowIndices)
  {
    if (bFirst)
    {
      assert(0 == iElement);
      bFirst = false;
    }
    else
    {
      assert(iElement > iPrevious);
    }

    iPrevious = iElement;
  }

  iPrevious = 0;
  bFirst = true;

  for (int iElement : oBlockStartColumnIndices)
  {
    if (bFirst)
    {
      assert(0 == iElement);
      bFirst = false;
    }
    else
    {
      assert(iElement > iPrevious);
    }

    iPrevious = iElement;
  }

  int iIndex = 0;
  for (int iElement : oBlockStartRowIndices)
  {
    aiBlockStartRowIndices_[iIndex] = iElement;
    ++iIndex;
  }

  iIndex = 0;
  for (int iElement : oBlockStartColumnIndices)
  {
    aiBlockStartColumnIndices_[iIndex] = iElement;
    ++iIndex;
  }

  // Check the provided zero block map
  assert(oIsZeroBlockMap.size() == static_cast<size_t>(iBlockStartRowIndexCount_));

  int iRow = 0;
  for (const auto& korList : oIsZeroBlockMap)
  {
    assert(korList.size() == static_cast<size_t>(iBlockStartColumnIndexCount_));

    int iCol = 0;
    for (const bool bIsZero : korList)
    {
      oIsZeroBlockMap_[iRow][iCol] = bIsZero;
      ++iCol;
    }

    ++iRow;
  }
}

int CBlockMatrixMap::GetBlockStartRowIndexCount() const
{
  return iBlockStartRowIndexCount_;
}

int CBlockMatrixMap::GetBlockStartColumnIndexCount() const
{
  return iBlockStartColumnIndexCount_;
}

int CBlockMatrixMap::GetBlockStartRowIndex(int iIndex) const
{
  assert(iIndex >= 0);
  assert(iIndex < iBlockStartRowIndexCount_);
  return aiBlockStartRowIndices_[iIndex];
}

int CBlockMatrixMap::GetBlockStartColumnIndex(int iIndex) const
{
  assert(iIndex >= 0);
  assert(iIndex < iBlockStartColumnIndexCount_);
  return aiBlockStartColumnIndices_[iIndex];
}

bool CBlockMatrixMap::IsZeroBlock(int iRowIndex, int iColIndex) const
{
  assert(iRowIndex >= 0);
  assert(iColIndex >= 0);
  assert(iRowIndex < iBlockStartRowIndexCount_);
  assert(iColIndex < iBlockStartColumnIndexCount_);

  return oIsZeroBlockMap_[iRowIndex][iColIndex];
}
