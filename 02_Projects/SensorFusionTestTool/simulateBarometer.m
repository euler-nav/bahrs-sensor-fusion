%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [sensorData] = simulateBarometer(refTraj, paramsFile, sensorId, deltaTemp, deltaPressure)
%simulateBarometer Summary of this function goes here
%   Detailed explanation goes here

    sensorData = SensorData;
    sensorParams = importBarometerParameters(paramsFile);
    trajDeltaTime = refTraj.time(2) - refTraj.time(1);

    deltaTime = getSensorDeltaTime(refTraj, sensorParams.Rate);
    ind = 1:round(deltaTime / trajDeltaTime):length(refTraj.time);

    sensorData.time = refTraj.time(ind);
    timeJitter = 200 * (1e-6) * rand(1, length(sensorData.time));
    sensorData.time = sensorData.time + timeJitter;

    sensorData.valid = true(1, length(sensorData.time));
    sensorData.signal = pressureFromHeightWithDelta(refTraj.POS_h(ind), deltaPressure, deltaTemp);
    
    offset = -sensorParams.Offset + 2 * sensorParams.Offset * rand;

    frequency = 1 / deltaTime;
    noise = (sensorParams.WhiteNoise * sqrt(frequency)) * randn(1, length(sensorData.time));

    sensorData.signal = (sensorData.signal - offset) + noise;

    sensorData.sensorId = sensorId;
end

