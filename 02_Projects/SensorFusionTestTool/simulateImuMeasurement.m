%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [sensorData] = simulateImuMeasurement(refTraj, sensorParams, sensorId)
%simulateImuMeasurement Summary of this function goes here
%   Detailed explanation goes here

    sensorData = SensorData;
    trajDeltaTime = refTraj.time(2) - refTraj.time(1);

    assert(sensorParams.ACCEL.Rate == sensorParams.GYRO.Rate, 'Gyro and Accel rates must be the same!');

    deltaTime = getSensorDeltaTime(refTraj, sensorParams.ACCEL.Rate);

    ind = 1:round(deltaTime / trajDeltaTime):length(refTraj.time);

    sensorData.time = refTraj.time(ind);
    timeJitter = 200 * (1e-6) * rand(1, length(sensorData.time));
    sensorData.time = sensorData.time + timeJitter;

    sensorData.valid = true(1, length(sensorData.time));
    sensorData.signal = zeros(6, length(sensorData.time));

    sensorData.signal(1:3, :) = simulate3dSensorError(refTraj.f_b(:, ind), sensorParams.ACCEL, deltaTime);
    sensorData.signal(4:6, :) = simulate3dSensorError(refTraj.ROT_ib_b(:, ind), sensorParams.GYRO, deltaTime);

    sensorData.sensorId = sensorId;
end
