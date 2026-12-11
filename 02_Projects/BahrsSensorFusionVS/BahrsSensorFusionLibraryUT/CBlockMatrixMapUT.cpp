/// @file CBlockMatrixMapUT.cpp
/// @brief Unit tests for the block matrix map.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "CBlockMatrixMap.h"

TEST(CBlockMatrixMap, Constructor)
{
  std::initializer_list<int> oBlockStartRowIndices = {0, 1, 3, 5};
  std::initializer_list<int> oBlockStartColumnIndices = {0, 1, 4, 6, 9};
  std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap = { {false, false, true, true, true},
                                                                         {false, false, true, true, false},
                                                                         {false, false, false, true, false},
                                                                         {true, true, false, false, false} };

  CBlockMatrixMap oBlockMap(oBlockStartRowIndices, oBlockStartColumnIndices, oIsZeroBlockMap);

  EXPECT_EQ(static_cast<int>(oBlockStartRowIndices.size()), oBlockMap.GetBlockStartRowIndexCount());
  EXPECT_EQ(static_cast<int>(oBlockStartColumnIndices.size()), oBlockMap.GetBlockStartColumnIndexCount());

  int iIndex = 0;

  for (int iElement : oBlockStartRowIndices)
  {
    EXPECT_EQ(oBlockMap.GetBlockStartRowIndex(iIndex), iElement);
    ++iIndex;
  }

  iIndex = 0;
  for (int iElement : oBlockStartColumnIndices)
  {
    EXPECT_EQ(oBlockMap.GetBlockStartColumnIndex(iIndex), iElement);
    ++iIndex;
  }

  // Asserts fall through in Release builds
#ifdef _DEBUG
  // Below we provide incorrect inputs and the program shall fall into assert
  EXPECT_DEATH(CBlockMatrixMap({ -1 }, { 0 }, { {true} }), "");
  EXPECT_DEATH(CBlockMatrixMap({ 0 }, { -1 }, { {true} }), "");

  EXPECT_DEATH(CBlockMatrixMap({ 0 }, { 0 }, { {true, false} }), "");
  EXPECT_DEATH(CBlockMatrixMap({ 0, 1 }, { 0 }, { {true} }), "");
  EXPECT_DEATH(CBlockMatrixMap({ 0 }, { 0, 1 }, { {true, false}, {true, false} }), "");
  EXPECT_DEATH(CBlockMatrixMap({ 0, 1, 2 }, { 0, 1 }, { {true}, {true} }), "");

  EXPECT_DEATH(CBlockMatrixMap({ 0, 0 }, { 0, 0 }, { {true, false}, {true, false} }), "");
  EXPECT_DEATH(CBlockMatrixMap({ 0, -1 }, { 0, -1 }, { {true, false}, {true, false} }), "");
#endif // _DEBUG

  int iRow = 0;
  for (const auto& orList : oIsZeroBlockMap)
  {
    int iCol = 0;

    EXPECT_EQ(oBlockStartColumnIndices.size(), orList.size());

    for (const bool& bIsZero : orList)
    {
      EXPECT_EQ(oBlockMap.IsZeroBlock(iRow, iCol), bIsZero);
      ++iCol;
    }

    ++iRow;
  }
}
