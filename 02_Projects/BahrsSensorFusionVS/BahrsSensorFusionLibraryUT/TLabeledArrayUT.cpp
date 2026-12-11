/// @file TLabeledArrayUT.cpp
/// @brief Implementation of UTs for the labeled array template.
/// @copyright Copyright 2023 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "gtest/gtest-typed-test.h"
#include "TLabeledArray.h"

/// We will test the template with several sets of labels and with different types of array elements.
/// The types include integers, bool, floating point numbers, an empty struct, and a class, plus pointers.

DECLARE_LABELED_ARRAY_TEMPLATE(SLabeleledArray1, eLabel1, eLabel2, eLabel3)
DECLARE_LABELED_ARRAY_TEMPLATE(SLabeleledArray2, eSome1)
DECLARE_LABELED_ARRAY_TEMPLATE(SLabeleledArray3, eRed, eBlue, eDog, eCat, eCar, eAnimal, eBike)

// Declare objects for testing
struct SEmptyStruct
{
};

class CDummyClass
{
  uint32_t uUnsigned_;
  float afArray_[7];
  SEmptyStruct oStruct_;
};

/// @brief A helper template for passing parameters to the Google test macros.
/// @tparam LabeledArrayType Labeled array struct containing declaration of the desired template
/// @tparam ArrayElementType Array element type
template<typename LabeledArrayType, typename ArrayElementType>
struct TTestParameters
{
  using SLabeledArray = LabeledArrayType;
  using ElementType = ArrayElementType;
};

template<typename T>
class TLabeledArrayTest : public ::testing::Test
{
};

TYPED_TEST_SUITE_P(TLabeledArrayTest);

/// @brief Test the begin() method.
/// Confirm that the method returns the pointer to the first array elements.
/// @param See Google test docs 
/// @param See Google test docs
TYPED_TEST_P(TLabeledArrayTest, Begin)
{
  using SLabeledArray = typename TypeParam::SLabeledArray;

  SLabeledArray::template TLabeledArray<typename TypeParam::ElementType> oLabeledArray;
  const auto* kopArray = oLabeledArray.begin();

  EXPECT_EQ(oLabeledArray.begin(), &oLabeledArray.data_[0]);
  EXPECT_EQ(kopArray, &oLabeledArray.data_[0]);

  SLabeledArray::template TLabeledArray<typename TypeParam::ElementType*> oLabeledArrayOfPointers;
  const auto* kopArrayOfPointers = oLabeledArrayOfPointers.begin();

  EXPECT_EQ(oLabeledArrayOfPointers.begin(), &oLabeledArrayOfPointers.data_[0]);
  EXPECT_EQ(kopArrayOfPointers, &oLabeledArrayOfPointers.data_[0]);
}

/// @brief Test the end() method.
/// Confirm that the method returns the pointer to the elements that follows the last array element.
TYPED_TEST_P(TLabeledArrayTest, End)
{
  using SLabeledArray = typename TypeParam::SLabeledArray;

  SLabeledArray::template TLabeledArray<typename TypeParam::ElementType> oLabeledArray;
  const auto* kopArray = oLabeledArray.end();

  EXPECT_EQ(oLabeledArray.end(), oLabeledArray.data_ + oLabeledArray.skuSize_);
  EXPECT_EQ(kopArray, oLabeledArray.data_ + oLabeledArray.skuSize_);

  SLabeledArray::template TLabeledArray<typename TypeParam::ElementType*> oLabeledArrayOfPointers;
  const auto* kopArrayOfPointers = oLabeledArrayOfPointers.end();

  EXPECT_EQ(oLabeledArrayOfPointers.end(), oLabeledArrayOfPointers.data_ + oLabeledArrayOfPointers.skuSize_);
  EXPECT_EQ(kopArrayOfPointers, oLabeledArrayOfPointers.data_ + oLabeledArrayOfPointers.skuSize_);
}

REGISTER_TYPED_TEST_SUITE_P(TLabeledArrayTest, Begin, End);

using CTypesToTestBeginEnd1 = ::testing::Types<TTestParameters<SLabeleledArray1, int8_t>,
                                               TTestParameters<SLabeleledArray1, int16_t>,
                                               TTestParameters<SLabeleledArray1, int32_t>,
                                               TTestParameters<SLabeleledArray1, int64_t>,
                                               TTestParameters<SLabeleledArray1, float>,
                                               TTestParameters<SLabeleledArray1, double>,
                                               TTestParameters<SLabeleledArray1, bool>,
                                               TTestParameters<SLabeleledArray1, SEmptyStruct>,
                                               TTestParameters<SLabeleledArray1, CDummyClass>>;


INSTANTIATE_TYPED_TEST_SUITE_P(TLabeledArrayTestBeginEnd1, TLabeledArrayTest, CTypesToTestBeginEnd1);

using CTypesToTestBeginEnd2 = ::testing::Types<TTestParameters<SLabeleledArray2, int8_t>,
                                               TTestParameters<SLabeleledArray2, int16_t>,
                                               TTestParameters<SLabeleledArray2, int32_t>,
                                               TTestParameters<SLabeleledArray2, int64_t>,
                                               TTestParameters<SLabeleledArray2, float>,
                                               TTestParameters<SLabeleledArray2, double>,
                                               TTestParameters<SLabeleledArray2, bool>,
                                               TTestParameters<SLabeleledArray2, SEmptyStruct>,
                                               TTestParameters<SLabeleledArray2, CDummyClass>>;


INSTANTIATE_TYPED_TEST_SUITE_P(TLabeledArrayTestBeginEnd2, TLabeledArrayTest, CTypesToTestBeginEnd2);

using CTypesToTestBeginEnd3 = ::testing::Types<TTestParameters<SLabeleledArray3, int8_t>,
                                               TTestParameters<SLabeleledArray3, int16_t>,
                                               TTestParameters<SLabeleledArray3, int32_t>,
                                               TTestParameters<SLabeleledArray3, int64_t>,
                                               TTestParameters<SLabeleledArray3, float>,
                                               TTestParameters<SLabeleledArray3, double>,
                                               TTestParameters<SLabeleledArray3, bool>,
                                               TTestParameters<SLabeleledArray3, SEmptyStruct>,
                                               TTestParameters<SLabeleledArray3, CDummyClass>>;


INSTANTIATE_TYPED_TEST_SUITE_P(TLabeledArrayTestBeginEnd3, TLabeledArrayTest, CTypesToTestBeginEnd3);

/// @brief Test square brackets operator
///
/// ## Test design
///
/// 1. Normal case. For 3 labeled arrays that have different labels, sizes, and element types we verify
///    that a value written to the array with the operator[] is the same as the content of the internal
///    data storage. Then we vefify that reading data with the operator[] provides the correct element of
///    the internal data storage.
///
/// 2. Death tests: the operator[] shall assert if label value is not in range.
TEST(LabeledArrayTest, SquareBrackets)
{
  using ELabels1 = typename SLabeleledArray1::EnumType;
  using ELabels2 = typename SLabeleledArray2::EnumType;
  using ELabels3 = typename SLabeleledArray3::EnumType;
  using CArray1 = SLabeleledArray1::TLabeledArray<uint16_t>;
  using CArray2 = SLabeleledArray2::TLabeledArray<double>;
  using CArray3 = SLabeleledArray3::TLabeledArray<bool>;

  CArray1 oLabeledArray1;
  CArray2 oLabeledArray2;
  CArray3 oLabeledArray3;

  const uint16_t auValuesArray1[CArray1::skuSize_] = {7U, 129U, 13674U};
  const double auValuesArray2[CArray2::skuSize_] = { -0.56 };
  const bool auValuesArray3[CArray3::skuSize_] = { true, true, false, true, false, false, true };

  for (unsigned uIndex = 0; uIndex < CArray1::skuSize_; ++uIndex)
  {
    ELabels1 eLabel = static_cast<ELabels1>(uIndex);
    oLabeledArray1[eLabel] = auValuesArray1[uIndex];

    EXPECT_EQ(oLabeledArray1.data_[uIndex], auValuesArray1[uIndex]);

    const CArray1& korArray = oLabeledArray1;

    EXPECT_EQ(oLabeledArray1.data_[uIndex], korArray[eLabel]);
    EXPECT_EQ(oLabeledArray1.data_[uIndex], oLabeledArray1[eLabel]);
  }

  for (unsigned uIndex = 0; uIndex < CArray2::skuSize_; ++uIndex)
  {
    ELabels2 eLabel = static_cast<ELabels2>(uIndex);
    oLabeledArray2[eLabel] = auValuesArray2[uIndex];

    EXPECT_EQ(oLabeledArray2.data_[uIndex], auValuesArray2[uIndex]);

    const CArray2& korArray = oLabeledArray2;

    EXPECT_EQ(oLabeledArray2.data_[uIndex], korArray[eLabel]);
    EXPECT_EQ(oLabeledArray2.data_[uIndex], oLabeledArray2[eLabel]);
  }

  for (unsigned uIndex = 0; uIndex < CArray3::skuSize_; ++uIndex)
  {
    ELabels3 eLabel = static_cast<ELabels3>(uIndex);
    oLabeledArray3[eLabel] = auValuesArray3[uIndex];

    EXPECT_EQ(oLabeledArray3.data_[uIndex], auValuesArray3[uIndex]);

    const CArray3& korArray = oLabeledArray3;

    EXPECT_EQ(oLabeledArray3.data_[uIndex], korArray[eLabel]);
    EXPECT_EQ(oLabeledArray3.data_[uIndex], oLabeledArray3[eLabel]);
  }

  EXPECT_DEBUG_DEATH(oLabeledArray1[static_cast<ELabels1>(CArray1::skuSize_)], "");
  EXPECT_DEBUG_DEATH(oLabeledArray1[static_cast<ELabels1>(CArray1::skuSize_ + 100U)], "");

  EXPECT_DEBUG_DEATH(oLabeledArray2[static_cast<ELabels2>(CArray2::skuSize_)], "");
  EXPECT_DEBUG_DEATH(oLabeledArray2[static_cast<ELabels2>(CArray2::skuSize_ + 12U)], "");

  EXPECT_DEBUG_DEATH(oLabeledArray3[static_cast<ELabels3>(CArray3::skuSize_)], "");
  EXPECT_DEBUG_DEATH(oLabeledArray3[static_cast<ELabels3>(CArray3::skuSize_ + 1003U)], "");
}

/// @brief Test constructors
/// Two non-trivial construstors need to be verified. More than one set of labels shall be considered.
TEST(LabeledArrayTest, Constructors)
{
  using ELabels1 = typename SLabeleledArray1::EnumType;
  using ELabels2 = typename SLabeleledArray2::EnumType;
  using ELabels3 = typename SLabeleledArray3::EnumType;

  struct STmpStruct
  {
    STmpStruct() = default;

    STmpStruct(uint32_t uValue) : uField_{ uValue }
    {
    }

    uint32_t uField_{ 0U };
  };

  using CArray1 = SLabeleledArray1::TLabeledArray<uint64_t>;
  using CArray2 = SLabeleledArray2::TLabeledArray<double>;
  using CArray3 = SLabeleledArray3::TLabeledArray<STmpStruct>;

  // Test the constructor that has only 1 argument
  uint64_t uRefValue1 = 256U, uRefValue2 = 789564U;
  double dRefValue1 = 6.0, dRefValue2 = -500.0;
  STmpStruct oRefValue1(25007U), oRefValue2(1001U);

  CArray1 oArray1_1{ uRefValue1 };
  CArray1 oArray1_2{ uRefValue2 };

  for (unsigned uIndex = 0; uIndex < CArray1::skuSize_; ++uIndex)
  {
    EXPECT_EQ(oArray1_1.data_[uIndex], uRefValue1);
    EXPECT_EQ(oArray1_2.data_[uIndex], uRefValue2);
  }

  CArray2 oArray2_1{ dRefValue1 };
  CArray2 oArray2_2{ dRefValue2 };

  for (unsigned uIndex = 0; uIndex < CArray2::skuSize_; ++uIndex)
  {
    EXPECT_EQ(oArray2_1.data_[uIndex], dRefValue1);
    EXPECT_EQ(oArray2_2.data_[uIndex], dRefValue2);
  }

  CArray3 oArray3_1{ oRefValue1 };
  CArray3 oArray3_2{ oRefValue2 };

  for (unsigned uIndex = 0; uIndex < CArray3::skuSize_; ++uIndex)
  {
    EXPECT_EQ(oArray3_1.data_[uIndex].uField_, oRefValue1.uField_);
    EXPECT_EQ(oArray3_2.data_[uIndex].uField_, oRefValue2.uField_);
  }

  // Test the constructor with the full number of values
  constexpr uint64_t auRefValuesConstexpr[CArray1::skuSize_]{165U, 785U, 987656U};
  constexpr CArray1 koArray1{ auRefValuesConstexpr[0], auRefValuesConstexpr[1], auRefValuesConstexpr[2]};

  uint64_t auRefValues[CArray1::skuSize_]{ 1065U, 7815U, 1987656U };
  CArray1 oArray1{ auRefValues[0], auRefValues[1], auRefValues[2] };

  for (unsigned uIndex = 0; uIndex < CArray1::skuSize_; ++uIndex)
  {
    EXPECT_EQ(koArray1.data_[uIndex], auRefValuesConstexpr[uIndex]);
    EXPECT_EQ(oArray1.data_[uIndex], auRefValues[uIndex]);
  }

  // We skip the CArry2 because it only has a constructor with 1 argument.

  uint32_t auRefValuesArray3[CArray3::skuSize_]{ 65U, 715U, 656U, 1897U, 8U, 0U, 187654U };
  CArray3 oArray3{ STmpStruct(auRefValuesArray3[0]), STmpStruct(auRefValuesArray3[1]), STmpStruct(auRefValuesArray3[2]),
                   STmpStruct(auRefValuesArray3[3]), STmpStruct(auRefValuesArray3[4]), STmpStruct(auRefValuesArray3[5]) ,
                   STmpStruct(auRefValuesArray3[6]) };

  for (unsigned uIndex = 0; uIndex < CArray3::skuSize_; ++uIndex)
  {
    EXPECT_EQ(oArray3.data_[uIndex].uField_, auRefValuesArray3[uIndex]);
  }
}

TEST(LabeledArrayTest, GetSensorLabels)
{
  auto oAllArrayLabels1 = SLabeleledArray1::GetSensorLabels();

  EXPECT_EQ(oAllArrayLabels1.size(), static_cast<size_t>(SLabeleledArray1::EnumType::eCount));
  EXPECT_EQ(oAllArrayLabels1[0], SLabeleledArray1::EnumType::eLabel1);
  EXPECT_EQ(oAllArrayLabels1[1], SLabeleledArray1::EnumType::eLabel2);
  EXPECT_EQ(oAllArrayLabels1[2], SLabeleledArray1::EnumType::eLabel3);

  auto oAllArrayLabels2 = SLabeleledArray2::GetSensorLabels();

  EXPECT_EQ(oAllArrayLabels2.size(), static_cast<size_t>(SLabeleledArray2::EnumType::eCount));
  EXPECT_EQ(oAllArrayLabels2[0], SLabeleledArray2::EnumType::eSome1);

  auto oAllArrayLabels3 = SLabeleledArray3::GetSensorLabels();

  EXPECT_EQ(oAllArrayLabels3.size(), static_cast<size_t>(SLabeleledArray3::EnumType::eCount));
  EXPECT_EQ(oAllArrayLabels3[0], SLabeleledArray3::EnumType::eRed);
  EXPECT_EQ(oAllArrayLabels3[1], SLabeleledArray3::EnumType::eBlue);
  EXPECT_EQ(oAllArrayLabels3[2], SLabeleledArray3::EnumType::eDog);
  EXPECT_EQ(oAllArrayLabels3[3], SLabeleledArray3::EnumType::eCat);
  EXPECT_EQ(oAllArrayLabels3[4], SLabeleledArray3::EnumType::eCar);
  EXPECT_EQ(oAllArrayLabels3[5], SLabeleledArray3::EnumType::eAnimal);
  EXPECT_EQ(oAllArrayLabels3[6], SLabeleledArray3::EnumType::eBike);
}

