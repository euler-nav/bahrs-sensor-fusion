%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

%% Clean-up

clear
close all
warning('on', 'backtrace')

root = pwd;
addpath(genpath(fullfile(root, 'SensorParameters')))
addpath(genpath(fullfile(root, 'Classes')))
addpath(genpath(fullfile(root, '..', '..', '99_3rd_party', 'm_IGRF-2.0')))
addpath(root)

tic

%% Configuration

testConfig.trajectoryFile = 'Data\climb_and_flight_wind_1800s_200Hz.mat';
testConfig.createInputFile = true;
testConfig.inputFileName = 'input.csv';
testConfig.useMexFuntionWriteInputFile = true;
testConfig.bahrsFiltersToPlot = [1]; % any subset of [1, 2, 3]
testConfig.magneticFiltersToPlot = [2]; % any subset of [1, 2, 3]
testConfig.plotImuMonitorDebugData = false;
testConfig.plotBarometerMonitorDebugData = false;
testConfig.plotAttitudeMonitorDebugData = false;
testConfig.plotVerticalChannelMonitorDebugData = false;
testConfig.plotMagneticHeadingMonitorDebugData = false;
testConfig.bahrsTestExePath = '..\BahrsSensorFusionVS\x64\Release\BahrsSystemSimulation.exe';
testConfig.bahrsVersion = 3;
testConfig.simulateFailures = [false, false, false, false, false, false, false, false, false];
testConfig.failureConfig = { FailureConfig(800, 1550, "bias", 1.5, 3), FailureConfig, FailureConfig, FailureConfig, FailureConfig, FailureConfig, FailureConfig, FailureConfig, FailureConfig };

%% Check config

if testConfig.bahrsVersion == 2
    testConfig.sensorsToSimulate = [SensorId.SCHA63T, SensorId.BMP384, SensorId.ICM20789IMU1,...
                                    SensorId.ICM20789IMU2, SensorId.ICM20789BARO1, SensorId.ICM20789BARO2,...
                                    SensorId.BMM150X1, SensorId.BMM150X2, SensorId.MMC5983];
    testConfig.outputFileNameImuMonitor = 'imu_monitor_debug_output_bahrs_v2.csv';
    testConfig.outputFileNameBarometerMonitor = 'barometer_monitor_debug_output_bahrs_v2.csv';
    testConfig.outputFileNameMagneticHeadingMonitor = 'magnetic_heading_monitor_debug_output_bahrs_v2.csv';
elseif testConfig.bahrsVersion == 3
    testConfig.sensorsToSimulate = [SensorId.SCHA63T, SensorId.ICP20100, SensorId.BMI270,...
                                    SensorId.BMP384, SensorId.ASM330, SensorId.LPS22,...
                                    SensorId.BMM350, SensorId.LIS3MDL, SensorId.MMC5983];
    testConfig.outputFileNameImuMonitor = 'imu_monitor_debug_output_bahrs_v3.csv';
    testConfig.outputFileNameBarometerMonitor = 'barometer_monitor_debug_output_bahrs_v3.csv';
    testConfig.outputFileNameMagneticHeadingMonitor = 'magnetic_heading_monitor_debug_output_bahrs_v3.csv';
else
    assert(false, "Unsupported BAHRS hardware version");
end

assert(length(testConfig.simulateFailures) == length(testConfig.sensorsToSimulate), "Config parameter length mismatch");
assert(length(testConfig.failureConfig) == length(testConfig.sensorsToSimulate), "Config parameter length mismatch");

%% Load data

load(testConfig.trajectoryFile);

%% Create working directory and navigate to it

resultsFolderName = datestr(now, 'yyyymmdd__HHMMSS');
mkdir(resultsFolderName);

if ~exist(resultsFolderName, 'dir')
    error("Failed to create directory %s.", resultsFolderName);
end

%% Simulate sensor data

cd(resultsFolderName);

fprintf('\n ### Simulating sensor signals... ');

objSensors = simulateSensorData(testConfig, TRAJ);

toc;

cd ..;

%% Write a file with algo inputs

cd(resultsFolderName);

if testConfig.createInputFile
    testConfig.useMexFuntionWriteInputFile = prepareWriteInputFileMex(testConfig.useMexFuntionWriteInputFile);
    fprintf('\n ### Creating input file...');
    createInputFile(objSensors, testConfig);
    fprintf('\n ### Input file created. ');
    toc;
end

cd ..;

%% Run processing

cd(resultsFolderName);

fprintf('\n ### Starting signal processing...');

commandString = sprintf('%s %s %d', ...
    strcat('..\', testConfig.bahrsTestExePath), ...
    testConfig.inputFileName, ...
    testConfig.bahrsVersion);

[status,result] = system(commandString);

fprintf('\n ### Signal processing finished. ');

if status ~= 0
    error("Call to BAHRS filter test completed with error code %d.", status);
end

toc;
cd ..;

%% Evaluation

cd(resultsFolderName);

fprintf('\n ### Evaluation...');

for i=1:1:length(testConfig.bahrsFiltersToPlot)
    bahrsFilterOutput = importBahrsOutputFile(sprintf("bahrs_sys_sim_bahrs_filter_%d_out.csv", testConfig.bahrsFiltersToPlot(i)));
    evaluateBahrsFilterResults(bahrsFilterOutput, TRAJ);
end

for i=1:1:length(testConfig.magneticFiltersToPlot)
    magneticFilterIndex = testConfig.magneticFiltersToPlot(i);
    magneticHeadingFilterOutput = importMagneticHeadingOutputFile(sprintf("magnetic_heading_filter_%d_out.csv", magneticFilterIndex));
    evaluateMagneticHeadingFilterResults(magneticHeadingFilterOutput, TRAJ, magneticFilterIndex);
end

if testConfig.plotImuMonitorDebugData
    evaluateImuMonitorResults(importImuMonitorOutputFile(testConfig.outputFileNameImuMonitor), testConfig, objSensors, TRAJ);
end

if testConfig.plotBarometerMonitorDebugData
    evaluateBaroMonitorResults(importBaroMonitorOutputFile(testConfig.outputFileNameBarometerMonitor));
end

if testConfig.plotAttitudeMonitorDebugData
    evaluateAttitudeMonitorResults(importAttitudeMonitorOutputFile("attitude_monitor_debug_output.csv"));
end

if testConfig.plotVerticalChannelMonitorDebugData
    evaluateVerticalChannelMonitorResults(importVerticalChannelMonitorOutputFile("vertical_channel_monitor_debug_output.csv"));
end

if testConfig.plotMagneticHeadingMonitorDebugData
    evaluateMagneticHeadingMonitorResults(importMagneticHeadingMonitorOutputFile(testConfig.outputFileNameMagneticHeadingMonitor));
end

fprintf('\n ### Evaluation finished.');

cd ..;

%% Print execution time

fprintf('\n\n');
toc;
