/// @file CBlockMatrixMap.h
/// @brief Block matrix map class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_BLOCK_MATRIX_MAP_H
#define C_BLOCK_MATRIX_MAP_H

#include <array>
#include <initializer_list>
#include "Eigen/Dense"

class CBlockMatrixMap
{
public:

  CBlockMatrixMap() = delete;

  CBlockMatrixMap(const CBlockMatrixMap& oSource) = delete;

  CBlockMatrixMap& operator=(const CBlockMatrixMap& oSource) = delete;

  CBlockMatrixMap(std::initializer_list<int> oBlockStartRowIndices,
                  std::initializer_list<int> oBlockStartColumnIndices,
                  std::initializer_list<std::initializer_list<bool>> oIsZeroBlockMap);

  int GetBlockStartRowIndexCount() const;
  int GetBlockStartColumnIndexCount() const;
  int GetBlockStartRowIndex(int iIndex) const;
  int GetBlockStartColumnIndex(int iIndex) const;

  bool IsZeroBlock(int iRowIndex, int iColIndex) const;

private:
  static constexpr int skiMaxBlockCount_{ 16 };
  std::array<int, skiMaxBlockCount_> aiBlockStartRowIndices_{};
  std::array<int, skiMaxBlockCount_> aiBlockStartColumnIndices_{};
  std::array<std::array<bool, skiMaxBlockCount_>, skiMaxBlockCount_> oIsZeroBlockMap_{};
  int iBlockStartRowIndexCount_{ 0 };
  int iBlockStartColumnIndexCount_{ 0 };

};

template<typename tType, int iRowsLeft, int iColsLeft, int iColsRight>
Eigen::Matrix<tType, iRowsLeft, iColsRight> MatrixProductBlockLeft(const Eigen::Matrix<tType, iRowsLeft, iColsLeft>& korLeft,
  const Eigen::Matrix<tType, iColsLeft, iColsRight>& korRight,
  const CBlockMatrixMap& korBlockMap)
{
  assert(korBlockMap.GetBlockStartRowIndex(korBlockMap.GetBlockStartRowIndexCount() - 1) < korLeft.rows());
  assert(korBlockMap.GetBlockStartColumnIndex(korBlockMap.GetBlockStartColumnIndexCount() - 1) < korLeft.cols());

  Eigen::Matrix<tType, iRowsLeft, iColsRight> oProduct;
  oProduct.setZero();

  // We loop through the blocks of the left operand
  const int kiStartRowIndexCount = korBlockMap.GetBlockStartRowIndexCount();
  const int kiStartColumnIndexCount = korBlockMap.GetBlockStartColumnIndexCount();

  for (int iStartRowIndex = 0; iStartRowIndex < kiStartRowIndexCount; ++iStartRowIndex)
  {
    for (int iStartColIndex = 0; iStartColIndex < kiStartColumnIndexCount; ++iStartColIndex)
    {
      if (false == korBlockMap.IsZeroBlock(iStartRowIndex, iStartColIndex))
      {
        int iRowsInBlock, iColsInBlock;
        int iStartRow = korBlockMap.GetBlockStartRowIndex(iStartRowIndex);
        int iStartCol = korBlockMap.GetBlockStartColumnIndex(iStartColIndex);

        if (iStartRowIndex == (kiStartRowIndexCount - 1))
        {
          iRowsInBlock = static_cast<int>(korLeft.rows()) - iStartRow;
        }
        else
        {
          iRowsInBlock = korBlockMap.GetBlockStartRowIndex(iStartRowIndex + 1) - iStartRow;
        }

        if (iStartColIndex == (kiStartColumnIndexCount - 1))
        {
          iColsInBlock = static_cast<int>(korLeft.cols()) - iStartCol;
        }
        else
        {
          iColsInBlock = korBlockMap.GetBlockStartColumnIndex(iStartColIndex + 1) - iStartCol;
        }

        // We compute the product of the nonzero block and rows of the right operand
        for (int iRow = 0; iRow < iRowsInBlock; ++iRow)
        {
          for (int iCol = 0; iCol < korRight.cols(); ++iCol)
          {
            for (int iTmp = 0; iTmp < iColsInBlock; ++iTmp)
            {
              oProduct(iStartRow + iRow, iCol) += (korLeft(iStartRow + iRow, iStartCol + iTmp) * korRight(iStartCol + iTmp, iCol));
            }
          }
        }
      }
    }
  }

  return oProduct;
}

template<typename tType, int iRowsLeft, int iColsLeft, int iColsRight>
Eigen::Matrix<tType, iRowsLeft, iColsRight> MatrixProductBlockRight(const Eigen::Matrix<tType, iRowsLeft, iColsLeft>& korLeft,
  const Eigen::Matrix<tType, iColsLeft, iColsRight>& korRight,
  const CBlockMatrixMap& korBlockMap)
{
  assert(korBlockMap.GetBlockStartRowIndex(korBlockMap.GetBlockStartRowIndexCount() - 1) < korRight.rows());
  assert(korBlockMap.GetBlockStartColumnIndex(korBlockMap.GetBlockStartColumnIndexCount() - 1) < korRight.cols());

  Eigen::Matrix<tType, iRowsLeft, iColsRight> oProduct;
  oProduct.setZero();

  // We loop through the blocks of the right operand
  const int kiStartRowIndexCount = korBlockMap.GetBlockStartRowIndexCount();
  const int kiStartColumnIndexCount = korBlockMap.GetBlockStartColumnIndexCount();

  for (int iStartRowIndex = 0; iStartRowIndex < kiStartRowIndexCount; ++iStartRowIndex)
  {
    for (int iStartColIndex = 0; iStartColIndex < kiStartColumnIndexCount; ++iStartColIndex)
    {
      if (false == korBlockMap.IsZeroBlock(iStartRowIndex, iStartColIndex))
      {
        int iRowsInBlock, iColsInBlock;
        int iStartRow = korBlockMap.GetBlockStartRowIndex(iStartRowIndex);
        int iStartCol = korBlockMap.GetBlockStartColumnIndex(iStartColIndex);

        if (iStartRowIndex == (kiStartRowIndexCount - 1))
        {
          iRowsInBlock = static_cast<int>(korRight.rows()) - iStartRow;
        }
        else
        {
          iRowsInBlock = korBlockMap.GetBlockStartRowIndex(iStartRowIndex + 1) - iStartRow;
        }

        if (iStartColIndex == (kiStartColumnIndexCount - 1))
        {
          iColsInBlock = static_cast<int>(korRight.cols()) - iStartCol;
        }
        else
        {
          iColsInBlock = korBlockMap.GetBlockStartColumnIndex(iStartColIndex + 1) - iStartCol;
        }

        // We compute the product of the nonzero block and rows of the right operand
        for (int iRow = 0; iRow < korLeft.rows(); ++iRow)
        {
          for (int iCol = 0; iCol < iColsInBlock; ++iCol)
          {
            for (int iTmp = 0; iTmp < iRowsInBlock; ++iTmp)
            {
              oProduct(iRow, iStartCol + iCol) += (korLeft(iRow, iStartRow + iTmp) * korRight(iStartRow + iTmp, iStartCol + iCol));
            }
          }
        }
      }
    }
  }

  return oProduct;
}

#endif // C_BLOCK_MATRIX_MAP_H