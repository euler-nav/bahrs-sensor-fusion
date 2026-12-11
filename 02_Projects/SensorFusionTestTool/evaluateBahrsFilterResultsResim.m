%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function evaluateBahrsFilterResultsResim(simOutput, px4_attitude, bahrs_flight_attitude)
%evaluateBahrsFilterResults Summary of this function goes here
%   Detailed explanation goes here


    fieldNames = fieldnames(simOutput);

    for i=1:1:length(fieldNames)
        simOutputMasked.(fieldNames{i}) = simOutput.(fieldNames{i})(simOutput.FilterMode == 2, :);
    end

    timeMasked = 1e-6 * simOutputMasked.TimeUs;

    %% Plot height and vertical velocity

    figure;
    subplot(2, 1, 1);
    plot(timeMasked, simOutputMasked.Height);
    grid on;
    ylabel('Height, [m]');
    legend('Estimated', 'Reference');

    subplot(2, 1, 2);
    plot(timeMasked, simOutputMasked.VelocityDown);
    grid on;
    ylabel('Vel D, [m/s]');
    xlabel('Time, [s]');

    %% Plot orientation
    eulerMasked = lib_quatToEulerV([simOutputMasked.QuatBodyToNedW, simOutputMasked.QuatBodyToNedX, simOutputMasked.QuatBodyToNedY, simOutputMasked.QuatBodyToNedZ]');
    eulerPx4 = lib_quatToEulerV([px4_attitude.q_0; px4_attitude.q_1; px4_attitude.q_2; px4_attitude.q_3]);

    if nargin == 3
        eulerBahrsFlight = lib_quatToEulerV([bahrs_flight_attitude.q_0; bahrs_flight_attitude.q_1; bahrs_flight_attitude.q_2; bahrs_flight_attitude.q_3]);
    end

    time_px4 = 1e-6 * px4_attitude.timestamp;
    time_bahrs_flight = 1e-6 * bahrs_flight_attitude.timestamp;
%    legend_entries = {'BAHRS resimulation', 'Pixhawk v6c EKF1'};
    legend_entries = {'BAHRS resimulation', 'GNSS-aided INS reference'};

    figure;
    ax1 = subplot(2, 1, 1);
    plot(timeMasked, eulerMasked(1, :) * 180/pi);
    hold on;
    plot(time_px4, eulerPx4(1, :) * 180/pi);

    if nargin == 3
        hold on;
        plot(time_bahrs_flight, eulerBahrsFlight(1, :) * 180/pi);
        legend_entries{end+1} = 'BAHRS flight test';
    end

    grid on;
    ylabel('Roll, [deg]');
    legend(legend_entries);

    ax2 = subplot(2, 1, 2);
    plot(timeMasked, eulerMasked(2, :) * 180/pi);
    hold on;
    plot(time_px4, eulerPx4(2, :) * 180/pi);

    if nargin == 3
        hold on;
        plot(time_bahrs_flight, eulerBahrsFlight(2, :) * 180/pi);
    end

    grid on;
    ylabel('Pitch, [deg]');
%
%     subplot(3, 1, 3);
%     plot(timeMasked, eulerMasked(3, :));
%     hold on;
%     plot(time_px4, eulerPx4(3, :));
%
%     if nargin == 3
%         hold on;
%         plot(time_bahrs_flight, eulerBahrsFlight(3, :));
%     end

%     grid on;
%     ylabel('Yaw, [rad]');
    xlabel('Time, [s]');
    linkaxes([ax1, ax2], 'x');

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

end

