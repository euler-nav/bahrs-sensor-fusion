%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [sensorData] = simulateMagnetometerMeasurement(refTraj, sensorParams, sensorId)
%simulateMagnetometerMeasurement Summary of this function goes here
%   Detailed explanation goes here

    sensorData = SensorData;
    trajDeltaTime = refTraj.time(2) - refTraj.time(1);

    deltaTime = getSensorDeltaTime(refTraj, sensorParams.Rate);

    ind = 1:round(deltaTime / trajDeltaTime):length(refTraj.time);

    sensorData.time = refTraj.time(ind);
    timeJitter = 200 * (1e-6) * rand(1, length(sensorData.time));
    sensorData.time = sensorData.time + timeJitter;

    sensorData.valid = true(1, length(sensorData.time));
    sensorData.signal = zeros(3, length(sensorData.time));

    % Simulate the induction vector in NED frame. The result is in
    % nanotesla.
    [B_north, B_east, B_down] = igrf(datenum(2024, 10, 5, 15, 22, 11), 180 / pi * refTraj.POS_phi(ind), 180 / pi * refTraj.POS_lambda(ind), 0.001 * refTraj.POS_h(ind), 'geodetic');

    % Combine the scalar components and convert to Gauss.
    B_n = 1e-5 * [B_north, B_east, B_down]';

    B_b = zeros(3, length(sensorData.time));
    q_nb = refTraj.ATT_q_nb(:, ind);

    for i=1:1:length(sensorData.time)
        B_b(:, i) = lib_quatToDcm(q_nb(:, i))' * B_n(:, i);
    end

    sensorData.signal = simulate3dSensorError(B_b, sensorParams, deltaTime);

    sensorData.sensorId = sensorId;
end
