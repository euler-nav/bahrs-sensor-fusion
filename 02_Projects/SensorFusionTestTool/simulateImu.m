%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [sensorData] = simulateImu(refTraj, paramsFile, sensorId)
%simulateIcm20789Imu Summary of this function goes here
%   Detailed explanation goes here

    sensorParams = importImuParameters(paramsFile);
    sensorData = simulateImuMeasurement(refTraj, sensorParams, sensorId);
end
