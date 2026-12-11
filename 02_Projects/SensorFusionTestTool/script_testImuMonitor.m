%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

%% Clean-up

clear
close all
warning('on', 'backtrace')

addpath(genpath('SensorParameters'))
addpath(genpath('Classes'))

tic

%% Configuration

testConfig.trajectoryFile = 'Data\climb_and_flight_wind_1800s_200Hz.mat';
testConfig.createInputFile = true;
testConfig.inputFileName = 'input.csv';
testConfig.useMexFuntionWriteInputFile = true;
testConfig.executablePath = '..\BahrsSensorFusionVS\x64\Release\ImuMonitorTest.exe';
testConfig.bahrsVersion = 2;
testConfig.simulateFailures = [true, false, false];
testConfig.failureConfig = { % Sensor 1
                             [FailureConfig(200, 600, "bias", 3, 1), FailureConfig(700, 1100, "ramp", 0.01, 2), FailureConfig(1200, 1600, "ramp", 0.02, 3),...
                              FailureConfig(200, 600, "ramp", -0.0003, 4), FailureConfig(700, 1100, "ramp", 0.00022, 5), FailureConfig(1200, 1600, "ramp", 0.000434, 6)],...
                             ... % Sensor 2
                             [FailureConfig(200, 600, "ramp", -3, 1), FailureConfig(700, 1100, "ramp", 0.02, 2), FailureConfig(1200, 1600, "ramp", -0.05, 3),...
                              FailureConfig(200, 600, "ramp", -0.0003, 4), FailureConfig(700, 1100, "ramp", 3, 5), FailureConfig(1200, 1600, "ramp", 0.000434, 6)],...
                             ... % Sensor 3
                             [FailureConfig(200, 600, "bias", 3, 1), FailureConfig(700, 1100, "ramp", -0.02, 2), FailureConfig(1200, 1600, "ramp", 0.05, 3),...
                              FailureConfig(200, 600, "ramp", -0.0003, 4), FailureConfig(700, 1100, "ramp", 0.00022, 5), FailureConfig(1200, 1600, "ramp", 0.000434, 6)]};

%% Check config

if testConfig.bahrsVersion == 2
    testConfig.sensorsToSimulate = [SensorId.SCHA63T, SensorId.ICM20789IMU1, SensorId.ICM20789IMU2];
    testConfig.outputFileName = 'imu_monitor_debug_output_bahrs_v2.csv';
elseif testConfig.bahrsVersion == 3
    testConfig.sensorsToSimulate = [SensorId.SCHA63T, SensorId.BMI270, SensorId.ASM330];
    testConfig.outputFileName = 'imu_monitor_debug_output_bahrs_v3.csv';
else
    assert(false, "Unsupported BAHRS hardware version");
end

assert(length(testConfig.sensorsToSimulate) == 3, "The IMU monitor test script shall simulate exactly 3 IMU sensors");
assert(length(testConfig.simulateFailures) == length(testConfig.sensorsToSimulate), "Config parameter length mismatch");
assert(length(testConfig.failureConfig) == length(testConfig.sensorsToSimulate), "Config parameter length mismatch");

%% Clean-up previous outputs

if exist(testConfig.inputFileName, 'file') == 2 && testConfig.createInputFile
    delete(testConfig.inputFileName);
end

if exist(testConfig.outputFileName, 'file') == 2
    delete(testConfig.outputFileName);
end

%% Load data

load(testConfig.trajectoryFile);

%% Simulate sensor data

fprintf('\n ### Simulating sensor signals... ');

objSensors = simulateSensorData(testConfig, TRAJ);

toc;

%% Write a file with algo inputs

if testConfig.createInputFile
    testConfig.useMexFuntionWriteInputFile = prepareWriteInputFileMex(testConfig.useMexFuntionWriteInputFile);
    fprintf('\n ### Creating input file...');
    createInputFile(objSensors, testConfig);
    fprintf('\n ### Input file created. ');
    toc;
end

%% Run processing

fprintf('\n ### Starting signal processing...');

commandString = sprintf('%s %s %d', testConfig.executablePath, testConfig.inputFileName, testConfig.bahrsVersion);
[status,result] = system(commandString);

fprintf('\n ### Signal processing finished. ');

toc;

%% Evaluation

fprintf('\n ### Evaluation...');

simOutput = importImuMonitorOutputFile(testConfig.outputFileName);

evaluateImuMonitorResults(simOutput, testConfig, objSensors, TRAJ);

fprintf('\n ### Evaluation finished.');

%% Print execution time

fprintf('\n\n');
toc;
