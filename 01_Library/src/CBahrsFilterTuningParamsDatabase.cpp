/// @file CBahrsFilterTuningParamsDatabase.cpp
/// @brief Implementation of the nested class.
/// @copyright Copyright 2023. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "CBahrsFilter.h"

const CBahrsFilter::STuningParams CBahrsFilter::CKfTuningParamsDatabase::oParamsIcm20789_
{
  // Initial standard deviations
  { 10.0F,                            // Height
    5.0F,                             // Velocity down
    { 1e-1F, 1e-1F, 3e-1F },          // Attitude
    { 2e-1F, 2e-1F, 2e-1F },          // Accelerometer biases
    { 1e-2F, 1e-2F, 1e-2F },          // Gyroscope biases
    { 1e-2F, 1e-2F, 1e-2F },          // Accelerometer scale factor
    { 1e-2F, 1e-2F, 1e-2F },          // Gyroscope scale factor
    { 0.5F, 0.5F, 0.5F } },           // NED acceleration

    // Input noise variances
    { { 0.005F, 0.005F, 0.005F }, // Accelerometer noise. Tuned for extreme vibrations in multicopters.
      { 4e-8F, 4e-8F, 4e-8F },  // Gyroscope noise, approx 2x angle random walk of ICM20789.
      { 2.2222e-5F, 2.2222e-5F, 2.2222e-5F }, // Accelerometer bias noise sigma^2 = 2 * p_inf / T_markov
      { 5.5556e-8F, 5.5556e-8F, 5.5556e-8F }, // Gyroscope bias noise sigma^2 = 2 * p_inf / T_markov
      { 5.5556e-8F, 5.5556e-8F, 5.5556e-8F }, // Accelerometer scale factor noise sigma^2 = 2 * p_inf / T_markov
      { 5.5556e-8F, 5.5556e-8F, 5.5556e-8F } }, // Gyroscope scale factor noise sigma^2 = 2 * p_inf / T_markov

    { { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for accel bias model
      { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for gyro bias model
      { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for accel scale factor model
      { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for gyro scale factor model
      { 2.0F, 2.0F, 2.0F } },        // Correlation time for NED acceleration model

  1.0F, // Gravity observation variance,[m^2/s^4]
  1.7F, // Threshold for measured specific force norm to allow gravity updates, [m/s^2]
  1.2F // Threshold for filtered specific force norm to allow gravity updates, [m/s^2]
};

const CBahrsFilter::STuningParams CBahrsFilter::CKfTuningParamsDatabase::oParamsScha63T_
{
  // Initial standard deviations
  { 10.0F,                            // Height
    5.0F,                             // Velocity down
    { 1e-1F, 1e-1F, 3e-1F },          // Attitude
    { 1e-1F, 1e-1F, 1e-1F },          // Accelerometer biases
    { 5e-3F, 5e-3F, 5e-3F },          // Gyroscope biases
    { 2e-3F, 2e-3F, 2e-3F },          // Accelerometer scale factor
    { 6e-3F, 6e-3F, 6e-3F },          // Gyroscope scale factor
    { 0.5F, 0.5F, 0.5F } },           // NED acceleration

  // Input noise variances
  { { 1.225e-5F, 1.225e-5F, 1.225e-5F }, // Accelerometer noise. Tuned for extreme vibrations in multicopters.
    { 9e-10F + 1e-8F, 9e-10F + 1e-8F, 9e-10F + 1e-8F }, // Gyroscope noise, approx 3x angle random walk of SCHA63T plus 1e-8 to compensate for neglected Earth rate
    { 5.555e-6F, 5.555e-6F, 5.555e-6F }, // Accelerometer bias noise sigma^2 = 2 * p_inf / T_markov
    { 1.3889e-8F, 1.3889e-8F, 1.3889e-8F }, // Gyroscope bias noise sigma^2 = 2 * p_inf / T_markov
    { 2.2222e-9F, 2.2222e-9F, 2.2222e-9F }, // Accelerometer scale factor noise sigma^2 = 2 * p_inf / T_markov
    { 2e-8F, 2e-8F, 2e-8F } }, // Gyroscope scale factor noise sigma^2 = 2 * p_inf / T_markov

  { { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for accel bias model
    { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for gyro bias model
    { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for accel scale factor model
    { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for gyro scale factor model
    { 2.0F, 2.0F, 2.0F } },        // Correlation time for NED acceleration model

  4.0F * 1.225e-5F, // Gravity observation variance,[m^2/s^4]
  0.2F, // Threshold for measured specific force norm to allow gravity updates, [m/s^2]
  0.2F // Threshold for filtered specific force norm to allow gravity updates, [m/s^2]
};

const CBahrsFilter::STuningParams CBahrsFilter::CKfTuningParamsDatabase::oParamsBmi270_
{
  // Initial standard deviations
  { 10.0F,                            // Height
    5.0F,                             // Velocity down
    { 1e-1F, 1e-1F, 3e-1F },          // Attitude
    { 1e-1F, 1e-1F, 1e-1F },          // Accelerometer biases
    { 5e-3F, 5e-3F, 5e-3F },          // Gyroscope biases
    { 2e-3F, 2e-3F, 2e-3F },          // Accelerometer scale factor
    { 1e-2F, 1e-2F, 1e-2F },          // Gyroscope scale factor
    { 0.5F, 0.5F, 0.5F } },           // NED acceleration

    // Input noise variances
    { { 0.0118F * 0.0118F, 0.0118F * 0.0118F, 0.0118F * 0.0118F }, // Accelerometer noise. Tuned for extreme vibrations in multicopters.
      { 5.9536e-8F + 1e-8F, 5.9536e-8F + 1e-8F, 5.9536e-8F + 1e-8F }, // Gyroscope noise, approx 2x angle random walk of BMI270 plus 1e-8 to compensate for neglected Earth rate
      { 5.555e-6F, 5.555e-6F, 5.555e-6F }, // Accelerometer bias noise sigma^2 = 2 * p_inf / T_markov
      { 1.3889e-8F, 1.3889e-8F, 1.3889e-8F }, // Gyroscope bias noise sigma^2 = 2 * p_inf / T_markov
      { 2.2222e-9F, 2.2222e-9F, 2.2222e-9F }, // Accelerometer scale factor noise sigma^2 = 2 * p_inf / T_markov
      { 5.5556e-8F, 5.5556e-8F, 5.5556e-8F } }, // Gyroscope scale factor noise sigma^2 = 2 * p_inf / T_markov

    { { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for accel bias model
      { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for gyro bias model
      { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for accel scale factor model
      { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for gyro scale factor model
      { 2.0F, 2.0F, 2.0F } },        // Correlation time for NED acceleration model

    4.0F * 0.0118F * 0.0118F, // Gravity observation variance,[m^2/s^4]
    0.5F, // Threshold for measured specific force norm to allow gravity updates, [m/s^2]
    0.5F // Threshold for filtered specific force norm to allow gravity updates, [m/s^2]
};

const CBahrsFilter::STuningParams CBahrsFilter::CKfTuningParamsDatabase::oParamsAsm330_
{
  // Initial standard deviations
  { 10.0F,                            // Height
    5.0F,                             // Velocity down
    { 1e-1F, 1e-1F, 3e-1F },          // Attitude
    { 1.5e-1F, 1.5e-1F, 1.5e-1F },    // Accelerometer biases
    { 1e-2F, 1e-2F, 1e-2F },          // Gyroscope biases
    { 1e-2F, 1e-2F, 1e-2F },          // Accelerometer scale factor
    { 1e-2F, 1e-2F, 1e-2F },          // Gyroscope scale factor
    { 0.5F, 0.5F, 0.5F } },           // NED acceleration

    // Input noise variances
    { { 0.0082F * 0.0082F, 0.0082F * 0.0082F, 0.0082F * 0.0082F }, // Accelerometer noise. Tuned for extreme vibrations in multicopters.
      { 1.4908e-8F + 1e-8F, 1.4908e-8F + 1e-8F, 1.4908e-8F + 1e-8F }, // Gyroscope noise, approx 2x angle random walk of ASM330 plus 1e-8 to compensate for neglected Earth rate
      { 1.25e-5F, 1.25e-5F, 1.25e-5F }, // Accelerometer bias noise sigma^2 = 2 * p_inf / T_markov
      { 5.5556e-8F, 5.5556e-8F, 5.5556e-8F }, // Gyroscope bias noise sigma^2 = 2 * p_inf / T_markov
      { 5.5556e-8F, 5.5556e-8F, 5.5556e-8F }, // Accelerometer scale factor noise sigma^2 = 2 * p_inf / T_markov
      { 5.5556e-8F, 5.5556e-8F, 5.5556e-8F } }, // Gyroscope scale factor noise sigma^2 = 2 * p_inf / T_markov

    { { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for accel bias model
      { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for gyro bias model
      { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for accel scale factor model
      { 3600.0F, 3600.0F, 3600.0F }, // Correlation time for gyro scale factor model
      { 2.0F, 2.0F, 2.0F } },        // Correlation time for NED acceleration model

    4.0F * 0.0082F * 0.0082F, // Gravity observation variance,[m^2/s^4]
    0.5F, // Threshold for measured specific force norm to allow gravity updates, [m/s^2]
    0.5F // Threshold for filtered specific force norm to allow gravity updates, [m/s^2]
};

const CBahrsFilter::STuningParams& CBahrsFilter::CKfTuningParamsDatabase::GetParams(NFusionLibCommon::ESensorId eImuModel)
{
  const CBahrsFilter::STuningParams* opParams { nullptr };

  switch (eImuModel)
  {
  case NFusionLibCommon::ESensorId::eScha63T:
    opParams = &oParamsScha63T_;
    break;
  case NFusionLibCommon::ESensorId::eIcm20789Imu1:
    // fallthrough
  case NFusionLibCommon::ESensorId::eIcm20789Imu2:
    opParams = &oParamsIcm20789_;
    break;
  case NFusionLibCommon::ESensorId::eBmi270:
    opParams = &oParamsBmi270_;
    break;
  case NFusionLibCommon::ESensorId::eAsm330:
    opParams = &oParamsAsm330_;
    break;
  default:
    assert(false);
    break;
  }

  return (*opParams);
}

float CBahrsFilter::CKfTuningParamsDatabase::GetPressureNoiseVar(NFusionLibCommon::ESensorId eBarometerModel)
{
  float fVar = 0.0F;

  switch (eBarometerModel)
  {
  case NFusionLibCommon::ESensorId::eBmp384:
    fVar = skfPressureNoiseVarBmp384_;
    break;
  case NFusionLibCommon::ESensorId::eIcm20789Baro1:
    // fallthrough
  case NFusionLibCommon::ESensorId::eIcm20789Baro2:
    fVar = skfPressureNoiseVarIcm20789_;
    break;
  case NFusionLibCommon::ESensorId::eLps22:
    fVar = skfPressureNoiseVarLps22_;
    break;
  case NFusionLibCommon::ESensorId::eIcp20100:
    fVar = skfPressureNoiseVarIcp20100_;
    break;
  default:
    assert(false);
    break;
  }

  return fVar;
}
