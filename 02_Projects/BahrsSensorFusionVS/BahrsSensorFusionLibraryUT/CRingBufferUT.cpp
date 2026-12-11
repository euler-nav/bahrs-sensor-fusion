/// @file CRingBufferUT.cpp
/// @brief Unit tests for the ring buffer class.
/// @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "CRingBuffer.h"

template<typename tType, int iCapacity> class CRingBufferAccessor
{
public:
  static int GetIndexLast(CRingBuffer<tType, iCapacity>& orRingBuffer)
  {
    return orRingBuffer.iLast_;
  }

  static int GetSize(CRingBuffer<tType, iCapacity>& orRingBuffer)
  {
    return orRingBuffer.iSize_;
  }

  static int GetCapacity(CRingBuffer<tType, iCapacity>& orRingBuffer)
  {
    return orRingBuffer.kiCapacity_;
  }

  static int GetDataArraySize(CRingBuffer<tType, iCapacity>& orRingBuffer)
  {
    return sizeof(orRingBuffer.atData_);
  }

  static tType* GetDataArray(CRingBuffer<tType, iCapacity>& orRingBuffer)
  {
    return orRingBuffer.atData_;
  }

private:

protected:

};

TEST(CRingBuffer, DefaultConstructor)
{
  CRingBuffer<int, 1> oIntBufferOne;
  CRingBuffer<int, 2> oIntBufferTwo;
  CRingBuffer<int, 3> oIntBufferThree;

  using CAccessorOne = CRingBufferAccessor<int, 1>;
  using CAccessorTwo = CRingBufferAccessor<int, 2>;
  using CAccessorThree = CRingBufferAccessor<int, 3>;

  EXPECT_EQ(-1, CAccessorOne::GetIndexLast(oIntBufferOne));
  EXPECT_EQ(-1, CAccessorTwo::GetIndexLast(oIntBufferTwo));
  EXPECT_EQ(-1, CAccessorThree::GetIndexLast(oIntBufferThree));

  EXPECT_EQ(0, CAccessorOne::GetSize(oIntBufferOne));
  EXPECT_EQ(0, CAccessorTwo::GetSize(oIntBufferTwo));
  EXPECT_EQ(0, CAccessorThree::GetSize(oIntBufferThree));

  EXPECT_EQ(1, CAccessorOne::GetCapacity(oIntBufferOne));
  EXPECT_EQ(2, CAccessorTwo::GetCapacity(oIntBufferTwo));
  EXPECT_EQ(3, CAccessorThree::GetCapacity(oIntBufferThree));

  EXPECT_EQ(1 * sizeof(int), CAccessorOne::GetDataArraySize(oIntBufferOne));
  EXPECT_EQ(2 * sizeof(int), CAccessorTwo::GetDataArraySize(oIntBufferTwo));
  EXPECT_EQ(3 * sizeof(int), CAccessorThree::GetDataArraySize(oIntBufferThree));
}

TEST(CRingBuffer, Add)
{
  CRingBuffer<int, 1> oIntBufferOne;
  CRingBuffer<int, 2> oIntBufferTwo;
  CRingBuffer<int, 3> oIntBufferThree;

  using CAccessorOne = CRingBufferAccessor<int, 1>;
  using CAccessorTwo = CRingBufferAccessor<int, 2>;
  using CAccessorThree = CRingBufferAccessor<int, 3>;

  constexpr int kiNumberOfValuesToAdd = 5;
  int aiValueToAdd[kiNumberOfValuesToAdd] = { 1, 2, 3, 4, 5 };

  int aiIndexLastOneRef[kiNumberOfValuesToAdd] = { 0, 0, 0, 0, 0 };
  int aiIndexLastTwoRef[kiNumberOfValuesToAdd] = { 0, 1, 0, 1, 0 };
  int aiIndexLastThreeRef[kiNumberOfValuesToAdd] = { 0, 1, 2, 0, 1 };

  int aiSizeOneRef[kiNumberOfValuesToAdd] = { 1, 1, 1, 1, 1 };
  int aiSizeTwoRef[kiNumberOfValuesToAdd] = { 1, 2, 2, 2, 2 };
  int aiSizeThreeRef[kiNumberOfValuesToAdd] = { 1, 2, 3, 3, 3 };

  for (int iValueIndex = 0; iValueIndex < kiNumberOfValuesToAdd; ++iValueIndex)
  {
    oIntBufferOne.Add(aiValueToAdd[iValueIndex]);
    oIntBufferTwo.Add(aiValueToAdd[iValueIndex]);
    oIntBufferThree.Add(aiValueToAdd[iValueIndex]);

    EXPECT_EQ(aiIndexLastOneRef[iValueIndex], CAccessorOne::GetIndexLast(oIntBufferOne));
    EXPECT_EQ(aiIndexLastTwoRef[iValueIndex], CAccessorTwo::GetIndexLast(oIntBufferTwo));
    EXPECT_EQ(aiIndexLastThreeRef[iValueIndex], CAccessorThree::GetIndexLast(oIntBufferThree));

    EXPECT_EQ(aiSizeOneRef[iValueIndex], CAccessorOne::GetSize(oIntBufferOne));
    EXPECT_EQ(aiSizeTwoRef[iValueIndex], CAccessorTwo::GetSize(oIntBufferTwo));
    EXPECT_EQ(aiSizeThreeRef[iValueIndex], CAccessorThree::GetSize(oIntBufferThree));

    // Check elements of the first buffer
    int* ipDataOne = CAccessorOne::GetDataArray(oIntBufferOne);

    for (int iElementIndex = 0; iElementIndex < aiSizeOneRef[iValueIndex]; ++iElementIndex)
    {
      EXPECT_EQ(aiValueToAdd[iValueIndex - iElementIndex], ipDataOne[aiIndexLastOneRef[iValueIndex - iElementIndex]]);
    }

    // Check elements of the second buffer
    int* ipDataTwo = CAccessorTwo::GetDataArray(oIntBufferTwo);

    for (int iElementIndex = 0; iElementIndex < aiSizeTwoRef[iValueIndex]; ++iElementIndex)
    {
      EXPECT_EQ(aiValueToAdd[iValueIndex - iElementIndex], ipDataTwo[aiIndexLastTwoRef[iValueIndex - iElementIndex]]);
    }

    // Check Elements of the third buffer
    int* ipDataThree = CAccessorThree::GetDataArray(oIntBufferThree);

    for (int iElementIndex = 0; iElementIndex < aiSizeThreeRef[iValueIndex]; ++iElementIndex)
    {
      EXPECT_EQ(aiValueToAdd[iValueIndex - iElementIndex], ipDataThree[aiIndexLastThreeRef[iValueIndex - iElementIndex]]);
    }
  }
}

TEST(CRingBuffer, Clear)
{
  CRingBuffer<int, 1> oIntBufferOne;
  CRingBuffer<int, 2> oIntBufferTwo;
  CRingBuffer<int, 3> oIntBufferThree;

  using CAccessorOne = CRingBufferAccessor<int, 1>;
  using CAccessorTwo = CRingBufferAccessor<int, 2>;
  using CAccessorThree = CRingBufferAccessor<int, 3>;

  constexpr int kiNumberOfValuesToAdd = 5;
  int aiValueToAdd[kiNumberOfValuesToAdd] = { 1, 2, 3, 4, 5 };

  for (int iValueIndex = 0; iValueIndex < kiNumberOfValuesToAdd; ++iValueIndex)
  {
    oIntBufferOne.Add(aiValueToAdd[iValueIndex]);
    oIntBufferTwo.Add(aiValueToAdd[iValueIndex]);
    oIntBufferThree.Add(aiValueToAdd[iValueIndex]);
  }

  oIntBufferOne.Clear();
  oIntBufferTwo.Clear();
  oIntBufferThree.Clear();

  EXPECT_EQ(-1, CAccessorOne::GetIndexLast(oIntBufferOne));
  EXPECT_EQ(-1, CAccessorTwo::GetIndexLast(oIntBufferTwo));
  EXPECT_EQ(-1, CAccessorThree::GetIndexLast(oIntBufferThree));

  EXPECT_EQ(0, CAccessorOne::GetSize(oIntBufferOne));
  EXPECT_EQ(0, CAccessorTwo::GetSize(oIntBufferTwo));
  EXPECT_EQ(0, CAccessorThree::GetSize(oIntBufferThree));

  EXPECT_EQ(1, CAccessorOne::GetCapacity(oIntBufferOne));
  EXPECT_EQ(2, CAccessorTwo::GetCapacity(oIntBufferTwo));
  EXPECT_EQ(3, CAccessorThree::GetCapacity(oIntBufferThree));

  EXPECT_EQ(1 * sizeof(int), CAccessorOne::GetDataArraySize(oIntBufferOne));
  EXPECT_EQ(2 * sizeof(int), CAccessorTwo::GetDataArraySize(oIntBufferTwo));
  EXPECT_EQ(3 * sizeof(int), CAccessorThree::GetDataArraySize(oIntBufferThree));
}

TEST(CRingBuffer, Capacity)
{
  CRingBuffer<int, 1> oIntBufferOne;
  CRingBuffer<int, 2> oIntBufferTwo;
  CRingBuffer<int, 3> oIntBufferThree;

  using CAccessorOne = CRingBufferAccessor<int, 1>;
  using CAccessorTwo = CRingBufferAccessor<int, 2>;
  using CAccessorThree = CRingBufferAccessor<int, 3>;

  EXPECT_EQ(oIntBufferOne.Capacity(), 1);
  EXPECT_EQ(oIntBufferTwo.Capacity(), 2);
  EXPECT_EQ(oIntBufferThree.Capacity(), 3);

  constexpr int kiNumberOfValuesToAdd = 5;
  int aiValueToAdd[kiNumberOfValuesToAdd] = { 1, 2, 3, 4, 5 };

  for (int iValueIndex = 0; iValueIndex < kiNumberOfValuesToAdd; ++iValueIndex)
  {
    EXPECT_EQ(oIntBufferOne.Capacity(), 1);
    EXPECT_EQ(oIntBufferTwo.Capacity(), 2);
    EXPECT_EQ(oIntBufferThree.Capacity(), 3);
  }
}

TEST(CRingBuffer, Size)
{
  CRingBuffer<int, 1> oIntBufferOne;
  CRingBuffer<int, 2> oIntBufferTwo;
  CRingBuffer<int, 3> oIntBufferThree;

  using CAccessorOne = CRingBufferAccessor<int, 1>;
  using CAccessorTwo = CRingBufferAccessor<int, 2>;
  using CAccessorThree = CRingBufferAccessor<int, 3>;

  constexpr int kiNumberOfValuesToAdd = 5;
  int aiValueToAdd[kiNumberOfValuesToAdd] = { 1, 2, 3, 4, 5 };

  int aiSizeOneRef[kiNumberOfValuesToAdd] = { 1, 1, 1, 1, 1 };
  int aiSizeTwoRef[kiNumberOfValuesToAdd] = { 1, 2, 2, 2, 2 };
  int aiSizeThreeRef[kiNumberOfValuesToAdd] = { 1, 2, 3, 3, 3 };

  for (int iValueIndex = 0; iValueIndex < kiNumberOfValuesToAdd; ++iValueIndex)
  {
    oIntBufferOne.Add(aiValueToAdd[iValueIndex]);
    oIntBufferTwo.Add(aiValueToAdd[iValueIndex]);
    oIntBufferThree.Add(aiValueToAdd[iValueIndex]);

    EXPECT_EQ(aiSizeOneRef[iValueIndex], oIntBufferOne.Size());
    EXPECT_EQ(aiSizeTwoRef[iValueIndex], oIntBufferTwo.Size());
    EXPECT_EQ(aiSizeThreeRef[iValueIndex], oIntBufferThree.Size());
  }
}

TEST(CRingBuffer, OperatorBrackets)
{
  CRingBuffer<int, 1> oIntBufferOne;
  CRingBuffer<int, 2> oIntBufferTwo;
  CRingBuffer<int, 3> oIntBufferThree;

  using CAccessorOne = CRingBufferAccessor<int, 1>;
  using CAccessorTwo = CRingBufferAccessor<int, 2>;
  using CAccessorThree = CRingBufferAccessor<int, 3>;

  constexpr int kiNumberOfValuesToAdd = 5;
  int aiValueToAdd[kiNumberOfValuesToAdd] = { 1, 2, 3, 4, 5 };

  int aiIndexLastOneRef[kiNumberOfValuesToAdd] = { 0, 0, 0, 0, 0 };
  int aiIndexLastTwoRef[kiNumberOfValuesToAdd] = { 0, 1, 0, 1, 0 };
  int aiIndexLastThreeRef[kiNumberOfValuesToAdd] = { 0, 1, 2, 0, 1 };

  int aiSizeOneRef[kiNumberOfValuesToAdd] = { 1, 1, 1, 1, 1 };
  int aiSizeTwoRef[kiNumberOfValuesToAdd] = { 1, 2, 2, 2, 2 };
  int aiSizeThreeRef[kiNumberOfValuesToAdd] = { 1, 2, 3, 3, 3 };

  for (int iValueIndex = 0; iValueIndex < kiNumberOfValuesToAdd; ++iValueIndex)
  {
    oIntBufferOne.Add(aiValueToAdd[iValueIndex]);
    oIntBufferTwo.Add(aiValueToAdd[iValueIndex]);
    oIntBufferThree.Add(aiValueToAdd[iValueIndex]);

    // Check elements of the first buffer
    for (int iElementIndex = 0; iElementIndex < aiSizeOneRef[iValueIndex]; ++iElementIndex)
    {
      EXPECT_EQ(aiValueToAdd[iValueIndex - (aiSizeOneRef[iValueIndex] - iElementIndex - 1)], oIntBufferOne(iElementIndex));
    }

    // Check elements of the second buffer
    for (int iElementIndex = 0; iElementIndex < aiSizeTwoRef[iValueIndex]; ++iElementIndex)
    {
      EXPECT_EQ(aiValueToAdd[iValueIndex - (aiSizeTwoRef[iValueIndex] - iElementIndex - 1)], oIntBufferTwo(iElementIndex));
    }

    // Check Elements of the third buffer
    for (int iElementIndex = 0; iElementIndex < aiSizeThreeRef[iValueIndex]; ++iElementIndex)
    {
      EXPECT_EQ(aiValueToAdd[iValueIndex - (aiSizeThreeRef[iValueIndex] - iElementIndex - 1)], oIntBufferThree(iElementIndex));
    }
  }
}

TEST(CRingBuffer, OperatorBracketsConst)
{
  using CRingBufferOne = CRingBuffer<int, 1>;
  using CRingBufferTwo = CRingBuffer<int, 2>;
  using CRingBufferThree = CRingBuffer<int, 3>;

  CRingBufferOne oIntBufferOne;
  CRingBufferTwo oIntBufferTwo;
  CRingBufferThree oIntBufferThree;

  using CAccessorOne = CRingBufferAccessor<int, 1>;
  using CAccessorTwo = CRingBufferAccessor<int, 2>;
  using CAccessorThree = CRingBufferAccessor<int, 3>;

  constexpr int kiNumberOfValuesToAdd = 5;
  int aiValueToAdd[kiNumberOfValuesToAdd] = { 1, 2, 3, 4, 5 };

  int aiIndexLastOneRef[kiNumberOfValuesToAdd] = { 0, 0, 0, 0, 0 };
  int aiIndexLastTwoRef[kiNumberOfValuesToAdd] = { 0, 1, 0, 1, 0 };
  int aiIndexLastThreeRef[kiNumberOfValuesToAdd] = { 0, 1, 2, 0, 1 };

  int aiSizeOneRef[kiNumberOfValuesToAdd] = { 1, 1, 1, 1, 1 };
  int aiSizeTwoRef[kiNumberOfValuesToAdd] = { 1, 2, 2, 2, 2 };
  int aiSizeThreeRef[kiNumberOfValuesToAdd] = { 1, 2, 3, 3, 3 };

  for (int iValueIndex = 0; iValueIndex < kiNumberOfValuesToAdd; ++iValueIndex)
  {
    oIntBufferOne.Add(aiValueToAdd[iValueIndex]);
    oIntBufferTwo.Add(aiValueToAdd[iValueIndex]);
    oIntBufferThree.Add(aiValueToAdd[iValueIndex]);

    // Check elements of the first buffer
    const CRingBufferOne& korIntBufferOne = oIntBufferOne;

    for (int iElementIndex = 0; iElementIndex < aiSizeOneRef[iValueIndex]; ++iElementIndex)
    {
      EXPECT_EQ(aiValueToAdd[iValueIndex - (aiSizeOneRef[iValueIndex] - iElementIndex - 1)], korIntBufferOne(iElementIndex));
    }

    // Check elements of the second buffer
    const CRingBufferTwo& korIntBufferTwo = oIntBufferTwo;

    for (int iElementIndex = 0; iElementIndex < aiSizeTwoRef[iValueIndex]; ++iElementIndex)
    {
      EXPECT_EQ(aiValueToAdd[iValueIndex - (aiSizeTwoRef[iValueIndex] - iElementIndex - 1)], korIntBufferTwo(iElementIndex));
    }

    // Check Elements of the third buffer
    const CRingBufferThree& korIntBufferThree = oIntBufferThree;

    for (int iElementIndex = 0; iElementIndex < aiSizeThreeRef[iValueIndex]; ++iElementIndex)
    {
      EXPECT_EQ(aiValueToAdd[iValueIndex - (aiSizeThreeRef[iValueIndex] - iElementIndex - 1)], korIntBufferThree(iElementIndex));
    }
  }
}
