%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [deltaTime] = getSensorDeltaTime(refTraj, requestedSensorRate)
%getSensorDeltaTime Summary of this function goes here
%   Detailed explanation goes here

    trajDeltaTime = refTraj.time(2) - refTraj.time(1);

    trajRate = round(1 / trajDeltaTime);

    if trajRate < requestedSensorRate
        deltaTime = trajDeltaTime;
        warning('Requested sensor rate is higher than the trajectory rate! Trajectory rate will be used for simulation.');
    else
        deltaTime = 1 / requestedSensorRate;
    end
end

