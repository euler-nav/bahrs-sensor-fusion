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
testConfig.inputFileName = 'input_barometer_monitor_test.csv';
testConfig.useMexFuntionWriteInputFile = true;
testConfig.outputFileName = 'barometer_monitor_debug_output.csv';
testConfig.executablePath = '..\BahrsSensorFusionVS\x64\Release\BaroMonitorTest.exe';
testConfig.bahrsVersion = 2;
testConfig.simulateFailures = [false, false, false];
testConfig.failureConfig = { FailureConfig(800, 1550, "ramp", 1.5, 1), ...
                             FailureConfig(800, 1550, "ramp", 1.5, 1), ...
                             FailureConfig(800, 1550, "ramp", 1.5, 1) };

%% Check config

if testConfig.bahrsVersion == 2
    testConfig.sensorsToSimulate = [SensorId.BMP384, SensorId.ICM20789BARO1, SensorId.ICM20789BARO2];
    testConfig.outputFileName = 'barometer_monitor_debug_output_bahrs_v2.csv';
elseif testConfig.bahrsVersion == 3
    testConfig.sensorsToSimulate = [SensorId.ICP20100, SensorId.BMP384, SensorId.LPS22];
    testConfig.outputFileName = 'barometer_monitor_debug_output_bahrs_v3.csv';
else
    assert(false, "Unsupported BAHRS hardware version");
end

assert(length(testConfig.sensorsToSimulate) == 3, "The barometer monitor test script shall simulate exactly 3 IMU sensors");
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

simOutput = importBaroMonitorOutputFile(testConfig.outputFileName);

evaluateBaroMonitorResults(simOutput);

fprintf('\n ### Evaluation finished.');

%% Print execution time

fprintf('\n\n');
toc;
