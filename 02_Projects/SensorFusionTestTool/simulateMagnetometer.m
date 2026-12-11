%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [sensorData] = simulateMagnetometer(refTraj, paramsFile, sensorId)
%simulateMagnetometer Summary of this function goes here
%   Detailed explanation goes here

    sensorParams = importMagnetometerParameters(paramsFile);
    sensorData = simulateMagnetometerMeasurement(refTraj, sensorParams, sensorId);
end
