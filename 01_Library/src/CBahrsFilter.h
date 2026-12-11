/// @file CBahrsFilter.h
/// @brief Declaration of the BAHRS filter.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#ifndef C_BAHRS_FILTER_H
#define C_BAHRS_FILTER_H

#include "CJosephFormBasedFilter.h"
#include "BahrsFilterApi.h"
#include "CRingBuffer.h"
#include "CLowPassFilter.h"

#define BAHRS_FILTER_ERROR_STATE_LEN 19
#define BAHRS_FILTER_OBSERVATION_COUNT 3

using CBahrsFilterBase = CJosephFormBasedFilter<float, BAHRS_FILTER_ERROR_STATE_LEN, BAHRS_FILTER_OBSERVATION_COUNT>;

/// @brief The class implements the BAHRS filter.
/// The filter estimates altitude, velocity downwards, and orientation of a vehicle. The filter
/// follows the <a href="https://navigation-expert.com/integrated_multisensor_navigation">generic navigation filter design</a>.
class CBahrsFilter : public CBahrsFilterBase
{
public:
  
  /// @brief Constructs BAHRS filter.
  /// @param eImuId ID of inertial sensor to receive inputs from.
  /// @param ePressureSensorId ID of a pressure sensor to receive inputs from.
  explicit CBahrsFilter(NFusionLibCommon::ESensorId eImuId, NFusionLibCommon::ESensorId ePressureSensorId);

  
  /// @brief Error state map of the filter. Helps to index elements of the error state vector and
  /// covariance matrix.
  class CErrorStateMap
  {
  public:
    CErrorStateMap() = default;

    /// @brief Enumeration of the components of the error state vector.
    enum class EErrorStates : int
    {
      eHeight_ = 0,   ///< Height
      eVelocityDown_, ///< Velocity downwards
      eAttitude_,     ///< Attitude error vector
      eAccelBias_,    ///< Accelerometer bias error
      eGyroBias_,     ///< Gyroscope bias error
      eAccelScaleFactor_, ///< Accelerometer scale factor error
      eGyroScaleFactor_,  ///< Gyroscope scale factor error
      eAccelerationNed_  ///< NED acceleration error
    };

    /// @brief Get start index of the error state component.
    /// @param eErrorState Error state label
    /// @return Start index of the error state component in the error state vector.
    static int StartIndex(EErrorStates eErrorState);

    /// @brief Extract height error from the error state vector.
    /// @param korErrorState Reference to the error state vector.
    /// @return Height error.
    static float Height(const CBahrsFilterBase::CErrorState_t& korErrorState);

    /// @brief Extract downwards velocity error from the error state vector.
    /// @param korErrorState Reference to the error state vector.
    /// @return Downwards velocity error.
    static float VelocityDown(const CBahrsFilterBase::CErrorState_t& korErrorState);

    /// @brief Extract the orientation error from the error state vector.
    /// @param korErrorState Reference to the error state vector.
    /// @return Orientation error vector.
    static Eigen::Vector2f Attitude(const CBahrsFilterBase::CErrorState_t& korErrorState);

    /// @brief Extract errors of the accelerometer bias from the error state vector.
    /// @param korErrorState Reference to the error state vector.
    /// @return A vector of accelerometer bias errors. 
    static Eigen::Vector3f AccelBias(const CBahrsFilterBase::CErrorState_t& korErrorState);

    /// @brief Extract errors of the gyroscope bias from the error state vector.
    /// @param korErrorState Reference to the error state vector.
    /// @return A vector of gyroscope bias errors. 
    static Eigen::Vector3f GyroBias(const CBahrsFilterBase::CErrorState_t& korErrorState);

    /// @brief Extract errors of the accelerometer scale factor from the error state vector.
    /// @param korErrorState Reference to the error state vector.
    /// @return A vector of accelerometer scale factor errors.
    static Eigen::Vector3f AccelScaleFactor(const CBahrsFilterBase::CErrorState_t& korErrorState);

    /// @brief Extract errors of the gyroscope scale factor from the error state vector.
    /// @param korErrorState Reference to the error state vector.
    /// @return A vector of gyroscope scale factor errors.
    static Eigen::Vector3f GyroScaleFactor(const CBahrsFilterBase::CErrorState_t& korErrorState);

    /// @brief Extract NED acceleration error from the error state vector.
    /// @param korErrorState Reference to the error state vector.
    /// @return NED acceleration error vector.
    static Eigen::Vector3f AccelerationNed(const CBahrsFilterBase::CErrorState_t& korErrorState);

  protected:

  private:
    static constexpr int skiHeightStartIndex_ { 0 };       ///< Position of the height error in the error state vector.
    static constexpr int skiVelocityDownStartIndex_ { 1 }; ///< Position of the downwards velocity error in the error state vector.
    static constexpr int skiAttitudeStartIndex_ { 2 };     ///< Position of the first element of the orientation error vector in the error state vector.
    static constexpr int skiAccelBiasStartIndex_ { 4 };    ///< Position of the first element of the accelerometer bias error in the error state vector.
    static constexpr int skiGyroBiasStartIndex_ { 7 };     ///< Position of the first element of the gyroscope bias error in the error state vector.
    static constexpr int skiAccelScaleFactorStartIndex_{ 10 }; ///< Position of the first element of the accelerometer scale factor error in the error state vector.
    static constexpr int skiGyroScaleFactorStartIndex_{ 13 };  ///< Position of the first element of the gyroscope scale factor error in the error state vector.
    static constexpr int skiAccelerationNedStartIndex_{ 16 }; ///< Position of the first element of the NED acceleration error in the error state vector.
  };

  /// @brief An alias for the error state type.
  using EErrorStates = CErrorStateMap::EErrorStates;

  /// @brief An enum for labeling of the body-frame axes.
  enum EAxesLabels : int
  {
    eAxisX = 0,
    eAxisY = 1,
    eAxisZ = 2
  };

  /// @brief Filter configuration parameters.
  struct SConfig
  {
    float fNominalDeltaTime_{ 0.01F }; ///< Nominal epoch delta time in seconds.
    float fThresholdSpecificForceNormMinusGravity_{ 0.8F }; ///< Threshold for the difference between specific force norm and gravity for filter initialization.
    float fMaxExtrapolationTime_{ 0.2F }; ///< Maximum allowed time interval for extrapolation of the state.
    float fNominalPressureDeltaTime_{ 0.04F }; ///< Nominal pressure measurement delta time in seconds.
    float fLowassCutoffFreq_{ 2.0F }; ///< Cutoff frequency of the low-pass filter for the specific force.
    float fMaxHeightVariance_{ 10000.0F }; ///< Upper threshold for height variance.
    float fAttitudeDivergenceVarianceThreshold_{ 0.0305F }; ///< Upper threshold for attitude divergence detection (pi / 18 squared by default).
    float fMaxPressureDataAge_{ 0.3F }; ///< Maximum pressure data delay for altitude updates.
    uint32_t uStandstillCounterThreshold_{ 100U }; ///< Threshold for the standstill counter to initialize the filter.
    float fThresholdFilteredMinusMeasuredSpecificForceNorm_{ 0.5F }; ///< Threshold for the difference between filtered and measured specific force norm. Used to initialize the filter.
  };

  /// @brief A struct to store variance of the input noise.
  struct SInputNoiseVariances
  {
    Eigen::Vector3f oAccelNoiseVar_;
    Eigen::Vector3f oGyroNoiseVar_;
    Eigen::Vector3f oAccelBiasNoiseVar_;
    Eigen::Vector3f oGyroBiasNoiseVar_;
    Eigen::Vector3f oAccelScaleFactorNoiseVar_;
    Eigen::Vector3f oGyroScaleFactorNoiseVar_;
  };

  /// @brief A struct to store correlation time of IMU bias Gaus-Markov process.
  struct SCorrelationTime
  {
      Eigen::Vector3f oAccelBias_;
      Eigen::Vector3f oGyroBias_;
      Eigen::Vector3f oAccelScaleFactor_;
      Eigen::Vector3f oGyroScaleFactor_;
      Eigen::Vector3f oAccelerationNed_;
  };

  /// @brief A struct of filter tuning parameters.
  struct STuningParams
  {
    NBahrsFilterApi::SBahrsStateStd oInitialStd_; ///< Initial standard deviation of the state vector.
    SInputNoiseVariances oNoiseVar_; ///< Variance of the input noise.
    SCorrelationTime oMarkovProcessConstants_; ///< Time constants for a 1st order Gauss-Markov model.
    float fGravityObservationVar_; ///< Gravity observation variance, [m^2/s^4]
    float fGravityUpdateThreshold1_; ///< Threshold for measured specific force norm to allow gravity updates, [m/s^2]
    float fGravityUpdateThreshold2_; ///< Threshold for filtered specific force norm to allow gravity updates, [m/s^2]
  };

  /// @brief A database of IMU dependent filter tuning parameters.
  class CKfTuningParamsDatabase
  {
  public:
    /// @brief Get parameters by IMU model.
    /// @param eImuModel IMU model label.
    /// @return Filter tuning parameters.
    static const STuningParams& GetParams(NFusionLibCommon::ESensorId eImuModel);

    /// @brief Get noise variance of pressure sensor.
    /// @param eBarometerModel ID of the barometer.
    /// @return Noise variance, [Pa^2/Hz]
    static float GetPressureNoiseVar(NFusionLibCommon::ESensorId eBarometerModel);
    
  protected:

  private:
    static const STuningParams oParamsIcm20789_; ///< Default parameters.
    static const STuningParams oParamsScha63T_; ///< Parameters for Murata SCHA63T.
    static const STuningParams oParamsBmi270_; ///< Parameters for Bosch BMI270.
    static const STuningParams oParamsAsm330_; ///< Parameters for STMicroelectronics ASM330.
    static constexpr float skfPressureNoiseVarBmp384_{ 0.24F * 0.24F }; ///< Noise variance of the BMP384 barometer, [Pa^2/Hz]
    static constexpr float skfPressureNoiseVarIcm20789_{ 2.0F * 2.0F }; ///< Noise variance of the ICM20789 barometer, [Pa^2/Hz]
    static constexpr float skfPressureNoiseVarLps22_{ 0.34F * 0.34F }; ///< Noise variance of the LPS22 barometer, [Pa^2/Hz]
    static constexpr float skfPressureNoiseVarIcp20100_{ 0.1F * 0.1F }; ///< Noise variance of the ICP-20100 barometer, [Pa^2/Hz]
  };

  /// @brief Input IMU data struct.
  /// The struct is used for internal buffering of valid IMU measurements and in signal processing.
  struct SImuData
  {
    uint64_t uTimestampUs_{ 0U };                        ///< Timestamp in microseconds.
    Eigen::Vector3f oSpecificForce_{ 0.0F, 0.0F, 0.0F }; ///< Measured specific force.
    Eigen::Vector3f oAngularRate_{ 0.0F, 0.0F, 0.0F };   ///< Measured angular rate.
  };

  const NFusionLibCommon::ESensorId keImuId_; ///< ID of an IMU to use as input source.
  const NFusionLibCommon::ESensorId kePressureSensorId_; ///< ID of a pressure sensor to use as input source.

  /// @brief Pass input to the filter.
  /// The function may need to be called within a critical section.
  /// @param korImuData Reference to IMU data struct.
  void SetInput(const NFusionLibCommon::SImuMeasurement& korImuData);

  /// @brief Pass input to the filter.
  /// The function may need to be called within a critical section.
  /// @param korPressureData Reference to pressure data struct.
  void SetInput(const NFusionLibCommon::SBarometerData& korPressureData);

  /// @brief Process inputs or make a snaphot of buffers before Step()
  /// The function may need to be called within a critical section.
  void PrepareInputs();

  /// @brief Clean-up at the end of an epoch.
  /// The function may need to be called within a critical section.
  void CompleteEpoch();

  /// @brief Retrieve output information.
  /// @return Filter output data.
  NBahrsFilterApi::SOutputData GetOutput();

  static constexpr int skiImuBufferCapacity_ { 3 }; ///< Length of IMU buffer.
  static constexpr int skiPressureBufferCapacity_ { 3 }; ///< Length of pressure data buffer.

  typedef CRingBuffer<SImuData, skiImuBufferCapacity_> CImuBuffer3_t;
  typedef CRingBuffer<NFusionLibCommon::SBarometerData, skiPressureBufferCapacity_> CPressureBuffer3_t;

protected:

private:
  /// @brief Auxiliary parameters precomputed in the beginning og the epoch and used later several times.
  struct SEpochAuxiliaryData
  {
    float fEpochDeltaTime_{ 0.0F }; ///< Epoch delta-time, [s]
    Eigen::Vector3f oMeanCompensatedSpecificForce_{ 0.0F, 0.0F, 0.0F }; ///< Compensated specific force (mean over the buffer).
    Eigen::Vector3f oLatestCompensatedSpecificForce_{ 0.0F, 0.0F, 0.0F }; ///< Compensated specific force.
    Eigen::Vector3f oAngularRateComp_{ 0.0F, 0.0F, 0.0F }; ///< Compensated angular rate.
    Eigen::Matrix3f oCnb_{ Eigen::Matrix3f::Identity() }; ///< Rotation matrix, from the body frame to the NED frame.
    float fIndicator1{ 1e6F }; ///< An indicator for gating of gravity updates.
    float fIndicator2{ 1e6F }; ///< An indicator for gating of gravity updates.
    float fSpecificForceVariance_{ 1e6F }; ///< Variance for measurements
    bool bIsExtrapolating_{ false }; ///< A flag to indicate that the filter is extrapolating data
  };

  struct SPersistentAuxiliaryData
  {
    bool bHeightDiverged_ { false };
    uint32_t uStandstillCounter_{ 0U };
  };

  /// @brief Select filter mode in the beginning of a new epoch.
  void selectMode() final;

  /// @brief Initialize filter.
  void init() final;

  /// @brief Predict the state vector.
  void predictState() final;

  /// @brief Prepare filter output.
  void prepareOutput() final;

  /// @brief Reset the filter.
  void Reset();

  /// @brief Alias for the covariance matrix type.
  using CCovarianceMatrix_t = CBahrsFilterBase::CCovarianceMatrix_t;

  /// @brief Compute input noise covariance matrix.
  /// @param orNoiseCovarianceMatrix Reference to the covariance matrix object.
  void noiseCovarianceMatrix(CCovarianceMatrix_t& orNoiseCovarianceMatrix) final;

  /// @brief Compute the A /// dt matrix.
  /// @param orTransitionMatrix Reference to the matrix object.
  void systemMatrixTimesDeltaTime(CCovarianceMatrix_t& orTransitionMatrix) final;

  /// @brief Get the block map of the system matrix A.
  /// @return Block map object.
  const CBlockMatrixMap& getSystemMatrixBlockMap() final;

  /// @brief Get the block map of the transposed system matrix A'.
  /// @return Block map object.
  const CBlockMatrixMap& getTransposedSystemMatrixBlockMap() final;

  /// @brief Compute innovations, etc. Populate the observation database.
  void prepareObservations() final;

  /// @brief Apply a correction to the state vector.
  void correctTotalState() final;

  /// @brief Actions to be performed after measurement updates.
  void postUpdateActions() final;

  /// @brief Compute derivative of the state vector.
  /// @param korSpecificForce Specific force.
  /// @param korAngularRate  Angular rate.
  /// @param korState Current state.
  /// @return State derivative.
  static NBahrsFilterApi::SBahrsState stateDerivative(const Eigen::Vector3f& korSpecificForce, const Eigen::Vector3f& korAngularRate, const SCorrelationTime& korCorrTime, const NBahrsFilterApi::SBahrsState& korState);

  /// @brief Predict the state vector using by means of the Runge-Kutte 4 method.
  /// @param korImuBuffer IMU buffer with required IMU measurements.
  /// @param fDeltaTime Delta time.
  /// @param korPreviousState Previous state.
  /// @return New state.
  static NBahrsFilterApi::SBahrsState predictStateRk4(const CImuBuffer3_t& korImuBuffer, float fDeltaTime, const SCorrelationTime& korCorrTime, const NBahrsFilterApi::SBahrsState& korPreviousState);

  /// @brief Initialize the state vector.
  /// @return 
  bool initializeState();

  /// @brief Initialization of the covariance matrix.
  /// @return 
  bool initializeCovariance();

  /// @brief Add attitude observation to the observation database.
  void addAltitudeObservation();

  /// @brief Add gravity observation to the observation database.
  void addGravityObservation();

  /// @brief Enter a special mode if height diverges.
  void handleHeightDivergence();

  /// @brief Check for heading divergence. Request a reset if attitude diverged.
  void handleAttitudeDivergence();

  // Configuration parameters
  static constexpr float skfGravity_{ 9.80F };
  const SConfig koConfig_;
  static const CBlockMatrixMap skoSystemMatrixBlockMap_;
  static const CBlockMatrixMap skoTransposedSystemMatrixBlockMap_;

  // Measurement storage
  CImuBuffer3_t oImuBufferTmp_; ///< This is a buffer that is updated at high rate by the SetInput() API.
  CPressureBuffer3_t oPressureBufferTmp_; ///< This is a buffer that is updated at high rate by the SetInput() API.
  CImuBuffer3_t oImuBuffer_; ///< This is a snapshot of inputs made in the beginning of an epoch.
  CPressureBuffer3_t oPressureBuffer_; ///< This is a snapshot of inputs made in the beginning of an epoch.

  // Core information
  NBahrsFilterApi::SBahrsState oStateVector_;
  uint64_t uFilterTimeUs_ { 0 };
  NBahrsFilterApi::SOutputData oOutput_;

  // Auxiliary objects
  uint64_t uLastUsedPressureTimestampUs_ { 0 };
  CLowpassFilter oFilteredSpecificForceX_; ///< Low-pass filter for the X component of specific force.
  CLowpassFilter oFilteredSpecificForceY_; ///< Low-pass filter for the Y component of specific force.
  CLowpassFilter oFilteredSpecificForceZ_; ///< Low-pass filter for the Z component of specific force.
  Eigen::Vector3f oFilteredSpecificForce_{ 0.0F, 0.0F, 0.0F }; ///< The latest value of the low-passed specific force
  SEpochAuxiliaryData oEpochAuxData_;
  bool bRequestSharedDataReset_ { false };
  SPersistentAuxiliaryData oPersistentAuxData_;

  friend class CBahrsFilterTest;
};

NBahrsFilterApi::SBahrsState operator*(float fScalar, const NBahrsFilterApi::SBahrsState& korState);

#endif // C_BAHRS_FILTER_H
