/// @file BahrsFilterApi.cpp
/// @brief Implementation of the BAHRS filter API.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "BahrsFilterApi.h"
#include "CBahrsFilter.h"

namespace NBahrsFilterApi
{
  namespace NBahrsV2
  {

    namespace
    {
      CBahrsFilter& getFilterInstance(uint32_t uFilterIndex)
      {
        using ESensorId = NFusionLibCommon::ESensorId;

        static std::array<CBahrsFilter, BAHRS_FILTER_COUNT> soFilter{ CBahrsFilter(ESensorId::eScha63T, ESensorId::eBmp384),
                                                                      CBahrsFilter(ESensorId::eIcm20789Imu1, ESensorId::eIcm20789Baro1),
                                                                      CBahrsFilter(ESensorId::eIcm20789Imu2, ESensorId::eIcm20789Baro2) };
        assert(uFilterIndex < BAHRS_FILTER_COUNT);
        return soFilter[uFilterIndex];
      }
    } // namespace

    void BahrsFilterSetInput(const NFusionLibCommon::SImuMeasurement& korImuData, uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).SetInput(korImuData);
    }

    void BahrsFilterSetInput(const NFusionLibCommon::SBarometerData& korPressureData, uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).SetInput(korPressureData);
    }

    void BahrsFilterPrepareInputs(uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).PrepareInputs();
    }

    void BahrsFilterStep(uint64_t uTimeUs, uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).Step(uTimeUs);
    }

    void BahrsFilterCompleteEpoch(uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).CompleteEpoch();
    }

    SOutputData BahrsFilterGetOutput(uint32_t uFilterIndex)
    {
      return getFilterInstance(uFilterIndex).GetOutput();
    }

    uint32_t GetBahrsFilterCount()
    {
      return BAHRS_FILTER_COUNT;
    }
  } // namespace NBahrsV2

  namespace NBahrsV3
  {

    namespace
    {
      CBahrsFilter& getFilterInstance(uint32_t uFilterIndex)
      {
        using ESensorId = NFusionLibCommon::ESensorId;

        static std::array<CBahrsFilter, BAHRS_FILTER_COUNT> soFilter{ CBahrsFilter(ESensorId::eScha63T, ESensorId::eIcp20100),
                                                                      CBahrsFilter(ESensorId::eBmi270, ESensorId::eBmp384),
                                                                      CBahrsFilter(ESensorId::eAsm330, ESensorId::eLps22) };
        assert(uFilterIndex < BAHRS_FILTER_COUNT);
        return soFilter[uFilterIndex];
      }
    } // namespace

    void BahrsFilterSetInput(const NFusionLibCommon::SImuMeasurement& korImuData, uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).SetInput(korImuData);
    }

    void BahrsFilterSetInput(const NFusionLibCommon::SBarometerData& korPressureData, uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).SetInput(korPressureData);
    }

    void BahrsFilterPrepareInputs(uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).PrepareInputs();
    }

    void BahrsFilterStep(uint64_t uTimeUs, uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).Step(uTimeUs);
    }

    void BahrsFilterCompleteEpoch(uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).CompleteEpoch();
    }

    SOutputData BahrsFilterGetOutput(uint32_t uFilterIndex)
    {
      return getFilterInstance(uFilterIndex).GetOutput();
    }

    uint32_t GetBahrsFilterCount()
    {
      return BAHRS_FILTER_COUNT;
    }
  } // namespace NBahrsV3
} // namespace NBahrsFilterApi