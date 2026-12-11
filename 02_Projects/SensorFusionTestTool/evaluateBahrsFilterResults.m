%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function evaluateBahrsFilterResults(simOutput, refTraj)
%evaluateBahrsFilterResults Summary of this function goes here
%   Detailed explanation goes here


    fieldNames = fieldnames(simOutput);
    
    for i=1:1:length(fieldNames)
        simOutputMasked.(fieldNames{i}) = simOutput.(fieldNames{i})(simOutput.FilterMode == 2, :);
    end
    
    timeMasked = 1e-6 * simOutputMasked.TimeUs;
    
    objError = computeErrors(timeMasked, simOutputMasked, refTraj);
    
    %% Plot height and vertical velocity

    figure;
    subplot(2, 1, 1);
    plot(timeMasked, simOutputMasked.Height);
    hold on;
    plot(refTraj.time, refTraj.POS_h);
    grid on;
    ylabel('Height, [m]');
    legend('Estimated', 'Reference');
    
    subplot(2, 1, 2);
    plot(timeMasked, simOutputMasked.VelocityDown);
    hold on;
    plot(refTraj.time, refTraj.VEL_e_n(3, :));
    grid on;
    ylabel('Vel D, [m/s]');
    xlabel('Time, [s]');
    
    %% Plot orientation
    eulerMasked = lib_quatToEulerV([simOutputMasked.QuatBodyToNedW, simOutputMasked.QuatBodyToNedX, simOutputMasked.QuatBodyToNedY, simOutputMasked.QuatBodyToNedZ]');
    
    figure;
    subplot(3, 1, 1);
    plot(timeMasked, eulerMasked(1, :));
    grid on;
    ylabel('Roll, [rad]');

    subplot(3, 1, 2);
    plot(timeMasked, eulerMasked(2, :));
    grid on;
    ylabel('Pitch, [rad]');
    
    subplot(3, 1, 3);
    plot(timeMasked, eulerMasked(3, :));
    grid on;
    ylabel('Yaw, [rad]');
    xlabel('Time, [s]');
    
    %% Accelerometer offsets
    
    figure;
    subplot(3, 1, 1);
    plot(timeMasked, simOutputMasked.AccelBiasX);
    hold on;
    plot(timeMasked, simOutputMasked.AccelBiasX + 3 * simOutputMasked.AccelBiasStdX, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.AccelBiasX - 3 * simOutputMasked.AccelBiasStdX, 'r');
    grid on;
    title('Accelerometer offsets, [m/s^2]');
    legend('Estimate', '\pm 3 \sigma');
    
    subplot(3, 1, 2);
    plot(timeMasked, simOutputMasked.AccelBiasY);
    hold on;
    plot(timeMasked, simOutputMasked.AccelBiasY + 3 * simOutputMasked.AccelBiasStdY, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.AccelBiasY - 3 * simOutputMasked.AccelBiasStdY, 'r');
    grid on;
    
    subplot(3, 1, 3);
    plot(timeMasked, simOutputMasked.AccelBiasZ);
    hold on;
    plot(timeMasked, simOutputMasked.AccelBiasZ + 3 * simOutputMasked.AccelBiasStdZ, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.AccelBiasZ - 3 * simOutputMasked.AccelBiasStdZ, 'r');
    grid on;
    xlabel('Time, [s]');
    
    %% Plot gyroscope offsets
    
    figure;
    subplot(3, 1, 1);
    plot(timeMasked, simOutputMasked.GyroBiasX);
    hold on;
    plot(timeMasked, simOutputMasked.GyroBiasX + 3 * simOutputMasked.GyroBiasStdX, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.GyroBiasX + -3 * simOutputMasked.GyroBiasStdX, 'r');
    grid on;
    title('Gyroscope offsets, [rad/s]');
    legend('Estimate', '\pm 3 \sigma');
    
    subplot(3, 1, 2);
    plot(timeMasked, simOutputMasked.GyroBiasY);
    hold on;
    plot(timeMasked, simOutputMasked.GyroBiasY + 3 * simOutputMasked.GyroBiasStdY, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.GyroBiasY - 3 * simOutputMasked.GyroBiasStdY, 'r');
    grid on;
    
    subplot(3, 1, 3);
    plot(timeMasked, simOutputMasked.GyroBiasZ);
    hold on;
    plot(timeMasked, simOutputMasked.GyroBiasZ + 3 * simOutputMasked.GyroBiasStdZ, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.GyroBiasZ - 3 * simOutputMasked.GyroBiasStdZ, 'r');
    grid on;
    xlabel('Time, [s]');
    
    %% Accelerometer scale factors
    
    figure;
    subplot(3, 1, 1);
    plot(timeMasked, simOutputMasked.AccelScaleFactorX);
    hold on;
    plot(timeMasked, simOutputMasked.AccelScaleFactorX + 3 * simOutputMasked.AccelScaleFactorStdX, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.AccelScaleFactorX - 3 * simOutputMasked.AccelScaleFactorStdX, 'r');
    grid on;
    title('Accelerometer scale factors, [-]');
    legend('Estimate', '\pm 3 \sigma');
    
    subplot(3, 1, 2);
    plot(timeMasked, simOutputMasked.AccelScaleFactorY);
    hold on;
    plot(timeMasked, simOutputMasked.AccelScaleFactorY + 3 * simOutputMasked.AccelScaleFactorStdY, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.AccelScaleFactorY - 3 * simOutputMasked.AccelScaleFactorStdY, 'r');
    grid on;
    
    subplot(3, 1, 3);
    plot(timeMasked, simOutputMasked.AccelScaleFactorZ);
    hold on;
    plot(timeMasked, simOutputMasked.AccelScaleFactorZ + 3 * simOutputMasked.AccelScaleFactorStdZ, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.AccelScaleFactorZ - 3 * simOutputMasked.AccelScaleFactorStdZ, 'r');
    grid on;
    xlabel('Time, [s]');
    
    %% Plot gyroscope scale factors
    
    figure;
    subplot(3, 1, 1);
    plot(timeMasked, simOutputMasked.GyroScaleFactorX);
    hold on;
    plot(timeMasked, simOutputMasked.GyroScaleFactorX + 3 * simOutputMasked.GyroScaleFactorStdX, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.GyroScaleFactorX - 3 * simOutputMasked.GyroScaleFactorStdX, 'r');
    grid on;
    title('Gyroscope scale factors, [-]');
    legend('Estimate', '\pm 3 \sigma');
    
    subplot(3, 1, 2);
    plot(timeMasked, simOutputMasked.GyroScaleFactorY);
    hold on;
    plot(timeMasked, simOutputMasked.GyroScaleFactorY + 3 * simOutputMasked.GyroScaleFactorStdY, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.GyroScaleFactorY - 3 * simOutputMasked.GyroScaleFactorStdY, 'r');
    grid on;
    
    subplot(3, 1, 3);
    plot(timeMasked, simOutputMasked.GyroScaleFactorZ);
    hold on;
    plot(timeMasked, simOutputMasked.GyroScaleFactorZ + 3 * simOutputMasked.GyroScaleFactorStdZ, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.GyroScaleFactorZ - 3 * simOutputMasked.GyroScaleFactorStdZ, 'r');
    grid on;
    xlabel('Time, [s]');
    
    %% Plot NED acceleration

    figure;
    subplot(3, 1, 1);
    plot(timeMasked, simOutputMasked.AccelerationN);
    hold on;
    plot(timeMasked, simOutputMasked.AccelerationN + 3 * simOutputMasked.AccelerationStdN, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.AccelerationN - 3 * simOutputMasked.AccelerationStdN, 'r');
    grid on;
    title('NED acceleration, [-]');
    legend('Estimate', '\pm 3 \sigma');

    subplot(3, 1, 2);
    plot(timeMasked, simOutputMasked.AccelerationE);
    hold on;
    plot(timeMasked, simOutputMasked.AccelerationE + 3 * simOutputMasked.AccelerationStdE, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.AccelerationE - 3 * simOutputMasked.AccelerationStdE, 'r');
    grid on;

    subplot(3, 1, 3);
    plot(timeMasked, simOutputMasked.AccelerationD);
    hold on;
    plot(timeMasked, simOutputMasked.AccelerationD + 3 * simOutputMasked.AccelerationStdD, 'r');
    hold on;
    plot(timeMasked, simOutputMasked.AccelerationD - 3 * simOutputMasked.AccelerationStdD, 'r');
    grid on;
    xlabel('Time, [s]');

    %% Plot height and velocity errors
    figure;
    subplot(2, 1, 1);
    plot(timeMasked, objError.Height);
    hold on;
    plot(timeMasked, 3 * simOutputMasked.HeightStd, 'r');
    hold on;
    plot(timeMasked, -3 * simOutputMasked.HeightStd, 'r');
    grid on;
    ylabel('[m]');
    title('Position and velocity errors');
    
    subplot(2, 1, 2);
    plot(timeMasked, objError.VelocityDown);
    hold on;
    plot(timeMasked, 3 * simOutputMasked.VelocityDownStd, 'r');
    hold on;
    plot(timeMasked, -3 * simOutputMasked.VelocityDownStd, 'r');
    grid on;
    ylabel('[m/s]');
    xlabel('Time, [s]');
    
    %% Plot orientation errors

    figure;
    subplot(3, 1, 1);
    plot(timeMasked, objError.Orientation(1, :));
    hold on;
    plot(timeMasked, 3 * simOutputMasked.AttitudeStd1, 'r');
    hold on;
    plot(timeMasked, -3 * simOutputMasked.AttitudeStd1, 'r');
    grid on;
    title('Orientation errors, [rad]');
    
    subplot(3, 1, 2);
    plot(timeMasked, objError.Orientation(2, :));
    hold on;
    plot(timeMasked, 3 * simOutputMasked.AttitudeStd2, 'r');
    hold on;
    plot(timeMasked, -3 * simOutputMasked.AttitudeStd2, 'r');
    grid on;
    
    subplot(3, 1, 3);
    plot(timeMasked, objError.Orientation(3, :));
    hold on;
    plot(timeMasked, 3 * simOutputMasked.AttitudeStd3, 'r');
    hold on;
    plot(timeMasked, -3 * simOutputMasked.AttitudeStd3, 'r');
    grid on;
    xlabel('Time, [s]');

end

