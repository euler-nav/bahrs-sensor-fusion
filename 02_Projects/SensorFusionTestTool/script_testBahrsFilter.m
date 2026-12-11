%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

%% Clean-up

clear
close all
warning('on', 'backtrace')

addpath(genpath('SensorParameters'))
addpath(genpath('Classes'))
addpath(genpath('..\..\99_3rd_party\m_IGRF-2.0'))

tic

%% Configuration

testConfig.trajectoryFile = 'Data\climb_and_flight_wind_1800s_200Hz.mat';
testConfig.createInputFile = true;
testConfig.inputFileName = 'input.csv';
testConfig.useMexFuntionWriteInputFile = true;
testConfig.outputFileNameBahrsFilter = 'output_bahrs_filter.csv';
testConfig.outputFileNameMagneticHeadingFilter = 'output_magnetic_heading_filter.csv';
testConfig.imuToUse = SensorId.SCHA63T;
testConfig.pressureSensorToUse = SensorId.BMP384;
testConfig.magnetometerToUse = SensorId.MMC5983;
testConfig.bahrsTestExePath = '..\BahrsSensorFusionVS\x64\Release\BahrsFilterTest.exe';

%% Check config
testConfig.sensorsToSimulate = [testConfig.imuToUse, testConfig.pressureSensorToUse, testConfig.magnetometerToUse];
testConfig.simulateFailures = [false, false, false];
testConfig.failureConfig = {FailureConfig, FailureConfig, FailureConfig};

assert(length(testConfig.simulateFailures) == length(testConfig.sensorsToSimulate), "Config parameter length mismatch");
assert(length(testConfig.failureConfig) == length(testConfig.sensorsToSimulate), "Config parameter length mismatch");
assert(any(testConfig.sensorsToSimulate == testConfig.magnetometerToUse), "Selected magnetometer is not included in sensorsToSimulate");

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

commandString = sprintf('%s %s %s %s %d %d %d', ...
    testConfig.bahrsTestExePath, ...
    testConfig.inputFileName, testConfig.outputFileNameBahrsFilter, testConfig.outputFileNameMagneticHeadingFilter, ...
    testConfig.imuToUse, testConfig.pressureSensorToUse, testConfig.magnetometerToUse);

[status,result] = system(commandString);

fprintf('\n ### Signal processing finished. ');

if status ~= 0
    error("Call to BAHRS filter test completed with error code %d.", status);
end

toc;

%% Evaluation

fprintf('\n ### Evaluation...');

bahrsFilterOutput = importBahrsOutputFile(testConfig.outputFileNameBahrsFilter);
magneticHeadingFilterOutput = importMagneticHeadingOutputFile(testConfig.outputFileNameMagneticHeadingFilter);

evaluateBahrsFilterResults(bahrsFilterOutput, TRAJ);
evaluateMagneticHeadingFilterResults(magneticHeadingFilterOutput, TRAJ);

fprintf('\n ### Evaluation finished.');

%% Print execution time

fprintf('\n\n');
toc;
