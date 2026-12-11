/// @file CBahrsFilterUT.cpp
/// @brief Unit tests for the BAHRS filter.
/// @copyright Copyright 2025 AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CBahrsFilter.h"
#include "gtest/gtest.h"
#include "NavigationUtilities.h"

class CBahrsFilterTest : public ::testing::Test
{
protected:

  using CSystemMatrix = CBahrsFilter::CCovarianceMatrix_t;

  auto& epochAuxData(CBahrsFilter& filter)
  {
    return filter.oEpochAuxData_;
  }

  auto& persistentAuxData(CBahrsFilter& filter)
  {
    return filter.oPersistentAuxData_;
  }

  auto& imuBuffer(CBahrsFilter& filter)
  {
    return filter.oImuBuffer_;
  }

  const auto& getSystemMatrixBlockMap(CBahrsFilter& filter)
  {
    return filter.getSystemMatrixBlockMap();
  }

  const auto& getTransposedSystemMatrixBlockMap(CBahrsFilter& filter)
  {
    return filter.getTransposedSystemMatrixBlockMap();
  }

  void systemMatrixTimesDeltaTime(CBahrsFilter& filter, CSystemMatrix& orSystemMatrix)
  {
    filter.systemMatrixTimesDeltaTime(orSystemMatrix);
  }

  static void verifyBlockStructure(const CSystemMatrix& korSystemMatrix, const CBlockMatrixMap& koBlockMap)
  {
    for (int iInd1 = 0; iInd1 < koBlockMap.GetBlockStartRowIndexCount(); ++iInd1)
    {
      for (int iInd2 = 0; iInd2 < koBlockMap.GetBlockStartColumnIndexCount(); ++iInd2)
      {
        const int iRowStart = koBlockMap.GetBlockStartRowIndex(iInd1);
        const int iColStart = koBlockMap.GetBlockStartColumnIndex(iInd2);

        const int iRowEnd = (iInd1 == (koBlockMap.GetBlockStartRowIndexCount() - 1)) ?
          static_cast<int>(korSystemMatrix.rows() - 1) : koBlockMap.GetBlockStartRowIndex(iInd1 + 1);

        const int iColEnd = (iInd2 == (koBlockMap.GetBlockStartColumnIndexCount() - 1)) ?
          static_cast<int>(korSystemMatrix.cols() - 1) : koBlockMap.GetBlockStartColumnIndex(iInd2 + 1);

        if (koBlockMap.IsZeroBlock(iInd1, iInd2))
        {
          for (int iRow = iRowStart; iRow < iRowEnd; ++iRow)
          {
            for (int iCol = iColStart; iCol < iColEnd; ++iCol)
            {
              EXPECT_EQ(korSystemMatrix(iRow, iCol), 0.0F);
            }
          }
        }
      }
    }
  }
};

/// ## Test design
/// The test aims to verify the map of the system matrix returned by @ref CBahrsFilter::systemMatrixTimesDeltaTime().
/// 
/// ### Test preconditions
/// -# The folowing fields of @ref CBahrsFilter::oEpochAuxData_ are set to arbitrary plausible values:
///     - @ref CBahrsFilter::SEpochAuxiliaryData::oCnb_
///     - @ref CBahrsFilter::SEpochAuxiliaryData::fEpochDeltaTime_
///     - @ref CBahrsFilter::SEpochAuxiliaryData::oMeanCompensatedSpecificForce_
/// -# IMU buffer is filled with arbitrary non-trivial plausible values and is full.
/// -# The field @ref CBahrsFilter::SPersistentAuxiliaryData::bHeightDiverged_ of the @ref CBahrsFilter::oPersistentAuxData_ is set to false.
/// 
/// ### Test steps
/// 1. Call @ref CBahrsFilter::systemMatrixTimesDeltaTime().
/// 2. Retrieve the block map by calling @ref CBahrsFilter::getSystemMatrixBlockMap().
/// 3. Verify that all entries of blocks marked by the map as zero blocks are actually zero in the transition matrix.
/// 4. Retrieve the block map of the transposed system matrix by calling @ref CBahrsFilter::getTransposedSystemMatrixBlockMap().
/// 5. Compute transposed system matrix
/// 6. Verify that all entries of blocks marked by the map as zero blocks are actually zero in the transposed system matrix.
/// 
/// The test shall be carried out for at least 3 sets of inputs.
TEST_F(CBahrsFilterTest, transitionMatrixBlockStructure)
{
  using SImuData = CBahrsFilter::SImuData;

  struct STestInput
  {
    Eigen::Matrix3f oCnb_;
    float fEpochDeltaTime_;
    Eigen::Vector3f oSpecificForceComp_;
    std::array<SImuData, 3> oImuDataBuffer_;
  };

  const std::vector<STestInput> koTestInputs{
      STestInput{ NNavigationUtilities::DcmFromQuaternion(NNavigationUtilities::QuaternionFromEuler(-0.5F, 0.0F, 2.87F)),
                  0.005F,
                  Eigen::Vector3f(0.29F, -0.50F, -9.81F),
                  {
                    SImuData{ 10'000'000U, {0.2F, -0.5F, -9.8F}, {-0.7F, 0.55F, 1.24F} },
                    SImuData{ 10'005'000U, {0.27F, -0.53F, -9.7F}, {-0.65F, 0.54F, 1.22F} },
                    SImuData{ 10'010'000U, {0.32F, -0.48F, -9.6F}, {-0.68F, 0.59F, 1.32F} }
                  }
      },
      STestInput{ NNavigationUtilities::DcmFromQuaternion(NNavigationUtilities::QuaternionFromEuler(2.5F, 1.3F, -0.75F)),
                  0.01F,
                  Eigen::Vector3f(0.0F, 0.0F, -9.88F),
                  {
                    SImuData{ 20'000'000U, {-0.1F, -0.4F, -9.8F}, {1.6F, 2.88F, -1.2F} },
                    SImuData{ 20'010'000U, {0.45F, 0.45F, -9.7F}, {0.87F, -0.52F, 3.09F} },
                    SImuData{ 20'020'000U, {2.2F, 0.5F, -9.6F}, {-0.98F, -4.22F, -2.37F} }
                  }
      },
      STestInput{ NNavigationUtilities::DcmFromQuaternion(NNavigationUtilities::QuaternionFromEuler(0.2F, -0.07F, 0.45F)),
                  0.02F,
                  Eigen::Vector3f(-0.3F, -0.05F, -7.81F),
                  {
                    SImuData{ 30'000'000U, {0.05F, -2.3F, -9.8F}, {-0.5F, 0.45F, 1.15F} },
                    SImuData{ 30'020'000U, {3.1F, -1.35F, -9.0F}, {-0.48F, 0.47F, 1.18F} },
                    SImuData{ 30'040'000U, {1.15F, 0.4F, -9.7F}, {-0.52F, 0.5F, 1.22F} }
                  }
      }
  };

  CBahrsFilter oFilter{ NFusionLibCommon::ESensorId::eScha63T, NFusionLibCommon::ESensorId::eIcm20789Baro2 };

  for (const auto& koTestInput : koTestInputs)
  {
    epochAuxData(oFilter).oCnb_ = koTestInput.oCnb_;
    epochAuxData(oFilter).fEpochDeltaTime_ = koTestInput.fEpochDeltaTime_;
    epochAuxData(oFilter).oMeanCompensatedSpecificForce_ = koTestInput.oSpecificForceComp_;

    for (const auto& oImuData : koTestInput.oImuDataBuffer_)
    {
      imuBuffer(oFilter).Add(oImuData);
    }

    CSystemMatrix oSystemMatrix;
    const auto& blockMap = getSystemMatrixBlockMap(oFilter);

    systemMatrixTimesDeltaTime(oFilter, oSystemMatrix);
    verifyBlockStructure(oSystemMatrix, blockMap);

    const auto& transposedBlockMap = getTransposedSystemMatrixBlockMap(oFilter);
    CSystemMatrix oTransposedSystemMatrix{ oSystemMatrix.transpose() };
    verifyBlockStructure(oTransposedSystemMatrix, transposedBlockMap);
  }
}
