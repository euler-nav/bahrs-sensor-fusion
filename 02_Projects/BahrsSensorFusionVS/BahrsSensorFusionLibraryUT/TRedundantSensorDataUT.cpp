/// @file TRedundantSensorDataUT.cpp
/// @brief Implementation of UTs for the redundant sensor data class template.
/// @copyright Copyright 2024 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "gtest/gtest.h"
#include "gtest/gtest-typed-test.h"
#include "CommonMonitorTypes.h"

namespace NMonitorTypes
{

  TEST(TRedundantSensorDataTest, SetGet)
  {
    struct STestMeasurement
    {
      uint32_t uVal_{ 0U };
      NFusionLibCommon::ESensorId eSensorId_{ NFusionLibCommon::ESensorId::eUnknown };
    };

    STestMeasurement oTestMeasurement;

    using CRedundantImuTestData = NMonitorTypes::TRedundantSensorData<STestMeasurement, NFusionLibCommon::ESensorId::eScha63T, NFusionLibCommon::ESensorId::eIcm20789Imu1, NFusionLibCommon::ESensorId::eIcm20789Imu2>;
    using ERedundantSensorLabels = CRedundantImuTestData::ERedundantSensorLabels;

    CRedundantImuTestData oRedundantData;

    // Successful set

    oTestMeasurement = { 1U, NFusionLibCommon::ESensorId::eScha63T };
    EXPECT_TRUE(oRedundantData.Set(oTestMeasurement));
    EXPECT_EQ(oRedundantData.oData_[ERedundantSensorLabels::eSensor1].uVal_, oTestMeasurement.uVal_);

    oTestMeasurement = { 2U, NFusionLibCommon::ESensorId::eScha63T };
    EXPECT_TRUE(oRedundantData.Set(oTestMeasurement));
    EXPECT_EQ(oRedundantData.oData_[ERedundantSensorLabels::eSensor1].uVal_, oTestMeasurement.uVal_);

    oTestMeasurement = { 3U, NFusionLibCommon::ESensorId::eIcm20789Imu1 };
    EXPECT_TRUE(oRedundantData.Set(oTestMeasurement));
    EXPECT_EQ(oRedundantData.oData_[ERedundantSensorLabels::eSensor2].uVal_, oTestMeasurement.uVal_);

    oTestMeasurement = { 4U, NFusionLibCommon::ESensorId::eIcm20789Imu1 };
    EXPECT_TRUE(oRedundantData.Set(oTestMeasurement));
    EXPECT_EQ(oRedundantData.oData_[ERedundantSensorLabels::eSensor2].uVal_, oTestMeasurement.uVal_);

    oTestMeasurement = { 51232U, NFusionLibCommon::ESensorId::eIcm20789Imu2 };
    EXPECT_TRUE(oRedundantData.Set(oTestMeasurement));
    EXPECT_EQ(oRedundantData.oData_[ERedundantSensorLabels::eSensor3].uVal_, oTestMeasurement.uVal_);

    oTestMeasurement = { 6789220U, NFusionLibCommon::ESensorId::eIcm20789Imu2 };
    EXPECT_TRUE(oRedundantData.Set(oTestMeasurement));
    EXPECT_EQ(oRedundantData.oData_[ERedundantSensorLabels::eSensor3].uVal_, oTestMeasurement.uVal_);

    // Failed set

    uint32_t uOldVal = oRedundantData.oData_[ERedundantSensorLabels::eSensor1].uVal_;
    EXPECT_FALSE(oRedundantData.Set({ 101U, NFusionLibCommon::ESensorId::eBmm150X1 }));
    EXPECT_EQ(oRedundantData.oData_[ERedundantSensorLabels::eSensor1].uVal_, uOldVal);

    uOldVal = oRedundantData.oData_[ERedundantSensorLabels::eSensor2].uVal_;
    EXPECT_FALSE(oRedundantData.Set({ 102U, NFusionLibCommon::ESensorId::eIcm20789Baro1 }));
    EXPECT_EQ(oRedundantData.oData_[ERedundantSensorLabels::eSensor2].uVal_, uOldVal);

    uOldVal = oRedundantData.oData_[ERedundantSensorLabels::eSensor3].uVal_;
    EXPECT_FALSE(oRedundantData.Set({ 103U, NFusionLibCommon::ESensorId::eMmc5983 }));
    EXPECT_EQ(oRedundantData.oData_[ERedundantSensorLabels::eSensor3].uVal_, uOldVal);

    // Get by index

    EXPECT_EQ(oRedundantData.Get(ERedundantSensorLabels::eSensor1).uVal_, oRedundantData.oData_[ERedundantSensorLabels::eSensor1].uVal_);
    EXPECT_EQ(oRedundantData.Get(ERedundantSensorLabels::eSensor1).eSensorId_, oRedundantData.oData_[ERedundantSensorLabels::eSensor1].eSensorId_);

    EXPECT_EQ(oRedundantData.Get(ERedundantSensorLabels::eSensor2).uVal_, oRedundantData.oData_[ERedundantSensorLabels::eSensor2].uVal_);
    EXPECT_EQ(oRedundantData.Get(ERedundantSensorLabels::eSensor2).eSensorId_, oRedundantData.oData_[ERedundantSensorLabels::eSensor2].eSensorId_);

    EXPECT_EQ(oRedundantData.Get(ERedundantSensorLabels::eSensor3).uVal_, oRedundantData.oData_[ERedundantSensorLabels::eSensor3].uVal_);
    EXPECT_EQ(oRedundantData.Get(ERedundantSensorLabels::eSensor3).eSensorId_, oRedundantData.oData_[ERedundantSensorLabels::eSensor3].eSensorId_);

    // Get by sensor ID successful

    EXPECT_EQ(oRedundantData.Get(NFusionLibCommon::ESensorId::eScha63T).uVal_, oRedundantData.oData_[ERedundantSensorLabels::eSensor1].uVal_);
    EXPECT_EQ(oRedundantData.Get(NFusionLibCommon::ESensorId::eScha63T).eSensorId_, oRedundantData.oData_[ERedundantSensorLabels::eSensor1].eSensorId_);

    EXPECT_EQ(oRedundantData.Get(NFusionLibCommon::ESensorId::eIcm20789Imu1).uVal_, oRedundantData.oData_[ERedundantSensorLabels::eSensor2].uVal_);
    EXPECT_EQ(oRedundantData.Get(NFusionLibCommon::ESensorId::eIcm20789Imu1).eSensorId_, oRedundantData.oData_[ERedundantSensorLabels::eSensor2].eSensorId_);

    EXPECT_EQ(oRedundantData.Get(NFusionLibCommon::ESensorId::eIcm20789Imu2).uVal_, oRedundantData.oData_[ERedundantSensorLabels::eSensor3].uVal_);
    EXPECT_EQ(oRedundantData.Get(NFusionLibCommon::ESensorId::eIcm20789Imu2).eSensorId_, oRedundantData.oData_[ERedundantSensorLabels::eSensor3].eSensorId_);

    // Get by sensor ID failed

    EXPECT_EQ(oRedundantData.Get(NFusionLibCommon::ESensorId::eBmm150X1).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
    EXPECT_EQ(oRedundantData.Get(NFusionLibCommon::ESensorId::eBmp384).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
    EXPECT_EQ(oRedundantData.Get(NFusionLibCommon::ESensorId::eMmc5983).eSensorId_, NFusionLibCommon::ESensorId::eUnknown);
  }
} // namespace NMonitorTypes

template<typename SensorDataType, NFusionLibCommon::ESensorId SensorId1, NFusionLibCommon::ESensorId SensorId2, NFusionLibCommon::ESensorId SensorId3>
struct TTestTemplateArgs
{
  using type = SensorDataType;
  static constexpr NFusionLibCommon::ESensorId eSensorId1{ SensorId1 };
  static constexpr NFusionLibCommon::ESensorId eSensorId2{ SensorId2 };
  static constexpr NFusionLibCommon::ESensorId eSensorId3{ SensorId3 };

  static constexpr std::array<NFusionLibCommon::ESensorId, 9> skoQueryIds_{ NFusionLibCommon::ESensorId::eBmm150X1,
                                                                            NFusionLibCommon::ESensorId::eBmm150X2,
                                                                            NFusionLibCommon::ESensorId::eMmc5983,
                                                                            NFusionLibCommon::ESensorId::eIcm20789Baro1,
                                                                            NFusionLibCommon::ESensorId::eIcm20789Baro2,
                                                                            NFusionLibCommon::ESensorId::eBmp384,
                                                                            NFusionLibCommon::ESensorId::eScha63T,
                                                                            NFusionLibCommon::ESensorId::eIcm20789Imu1,
                                                                            NFusionLibCommon::ESensorId::eIcm20789Imu2 };
};

template<typename T>
class TRedundantSensorDataTest : public testing::Test
{
};

using CTestTypes = ::testing::Types<
  TTestTemplateArgs<int16_t, NFusionLibCommon::ESensorId::eIcm20789Imu1, NFusionLibCommon::ESensorId::eIcm20789Imu2, NFusionLibCommon::ESensorId::eScha63T>,
  TTestTemplateArgs<uint32_t, NFusionLibCommon::ESensorId::eScha63T, NFusionLibCommon::ESensorId::eIcm20789Imu2, NFusionLibCommon::ESensorId::eIcm20789Imu1>,
  TTestTemplateArgs<double, NFusionLibCommon::ESensorId::eBmp384, NFusionLibCommon::ESensorId::eIcm20789Baro1, NFusionLibCommon::ESensorId::eIcm20789Baro2>>;

TYPED_TEST_SUITE(TRedundantSensorDataTest, CTestTypes);

TYPED_TEST(TRedundantSensorDataTest, IsSensorSupported)
{
  using CRedundantSensorData = NMonitorTypes::TRedundantSensorData<typename TypeParam::type, TypeParam::eSensorId1, TypeParam::eSensorId2, TypeParam::eSensorId3>;

  for (NFusionLibCommon::ESensorId eSensorId : TypeParam::skoQueryIds_)
  {
    if ((eSensorId == TypeParam::eSensorId1) || (eSensorId == TypeParam::eSensorId2) || (eSensorId == TypeParam::eSensorId3))
    {
      EXPECT_TRUE(CRedundantSensorData::IsSensorSupported(eSensorId));
    }
    else
    {
      EXPECT_FALSE(CRedundantSensorData::IsSensorSupported(eSensorId));
    }
  }
}

TYPED_TEST(TRedundantSensorDataTest, IndexOf)
{
  using CRedundantSensorData = NMonitorTypes::TRedundantSensorData<typename TypeParam::type, TypeParam::eSensorId1, TypeParam::eSensorId2, TypeParam::eSensorId3>;

  for (NFusionLibCommon::ESensorId eSensorId : TypeParam::skoQueryIds_)
  {
    if (eSensorId == TypeParam::eSensorId1)
    {
      EXPECT_EQ(CRedundantSensorData::IndexOf(eSensorId), CRedundantSensorData::ERedundantSensorLabels::eSensor1);
    }
    else if (eSensorId == TypeParam::eSensorId2)
    {
      EXPECT_EQ(CRedundantSensorData::IndexOf(eSensorId), CRedundantSensorData::ERedundantSensorLabels::eSensor2);
    }
    else if (eSensorId == TypeParam::eSensorId3)
    {
      EXPECT_EQ(CRedundantSensorData::IndexOf(eSensorId), CRedundantSensorData::ERedundantSensorLabels::eSensor3);
    }
    else
    {
      EXPECT_EQ(CRedundantSensorData::IndexOf(eSensorId), CRedundantSensorData::ERedundantSensorLabels::eCount);
    }
  }
}

