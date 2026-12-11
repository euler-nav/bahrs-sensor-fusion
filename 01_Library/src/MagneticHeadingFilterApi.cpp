/// @file MagneticHeadingFilterApi.cpp
/// @brief Implementation of the magnetic heading filter API.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CMagneticHeadingFilter.h"
#include "MagneticHeadingFilterApi.h"
#include "MeasurementStructs.h"
#include <array>
#include <cassert>

namespace NMagneticHeadingFilterApi
{
  namespace NBahrsV2
  {
    namespace
    {
      static constexpr uint32_t skuMagneticHeadingFilterCount{3U};

      CMagneticHeadingFilter& getFilterInstance(uint32_t uFilterIndex)
      {
        using ESensorId = NFusionLibCommon::ESensorId;

        static std::array<CMagneticHeadingFilter, skuMagneticHeadingFilterCount> soFilter{ CMagneticHeadingFilter(ESensorId::eMmc5983),
                                                                                           CMagneticHeadingFilter(ESensorId::eBmm150X1),
                                                                                           CMagneticHeadingFilter(ESensorId::eBmm150X2) };
        assert(uFilterIndex < skuMagneticHeadingFilterCount);
        return soFilter[uFilterIndex];
      }
    } // namespace

    void MagneticHeadingFilterSetInput(uint64_t uAttitudeTimeUs, float fRoll, float fPitch, uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).SetInput(uAttitudeTimeUs, fRoll, fPitch);
    }

    void MagneticHeadingFilterPrepareInputs(uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).PrepareInputs();
    }

    void MagneticHeadingFilterStep(uint64_t uCurrentTimeUs_, const NFusionLibCommon::SMagnetometerData& orMagnetometerData, uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).Step(uCurrentTimeUs_, orMagnetometerData);
    }

    SOutputData MagneticHeadingFilterGetOutput(uint32_t uFilterIndex)
    {
      return getFilterInstance(uFilterIndex).GetOutput();
    }

    void MagneticHeadingFilterReset(uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).Reset();
    }

    uint32_t GetMagneticHeadingFilterCount()
    {
      return skuMagneticHeadingFilterCount;
    }
  } // namespace NBahrsV2

  namespace NBahrsV3
  {
    namespace
    {
      static constexpr uint32_t skuMagneticHeadingFilterCount{3U};

      CMagneticHeadingFilter& getFilterInstance(uint32_t uFilterIndex)
      {
        using ESensorId = NFusionLibCommon::ESensorId;

        static std::array<CMagneticHeadingFilter, skuMagneticHeadingFilterCount> soFilter{ CMagneticHeadingFilter(ESensorId::eMmc5983),
                                                                                           CMagneticHeadingFilter(ESensorId::eBmm350),
                                                                                           CMagneticHeadingFilter(ESensorId::eLis3Mdl) };
        assert(uFilterIndex < skuMagneticHeadingFilterCount);
        return soFilter[uFilterIndex];
      }
    } // namespace

    void MagneticHeadingFilterSetInput(uint64_t uAttitudeTimeUs, float fRoll, float fPitch, uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).SetInput(uAttitudeTimeUs, fRoll, fPitch);
    }

    void MagneticHeadingFilterPrepareInputs(uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).PrepareInputs();
    }

    void MagneticHeadingFilterStep(uint64_t uCurrentTimeUs_, const NFusionLibCommon::SMagnetometerData& orMagnetometerData, uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).Step(uCurrentTimeUs_, orMagnetometerData);
    }

    SOutputData MagneticHeadingFilterGetOutput(uint32_t uFilterIndex)
    {
      return getFilterInstance(uFilterIndex).GetOutput();
    }

    void MagneticHeadingFilterReset(uint32_t uFilterIndex)
    {
      getFilterInstance(uFilterIndex).Reset();
    }

    uint32_t GetMagneticHeadingFilterCount()
    {
      return skuMagneticHeadingFilterCount;
    }
  } // namespace NBahrsV3
} // namespace NMagneticHeadingFilterApi
