%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [objSensors] = simulateSensorData(config, refTraj)
%simulateSensorData Summary of this function goes here
%   Detailed explanation goes here
 
    objSensors = cell(1, length(config.sensorsToSimulate));

    deltaTemp = -20 + 40 * rand;
    deltaPressure = -50 + 100 * rand;

    for i=1:1:length(config.sensorsToSimulate)
        switch(config.sensorsToSimulate(i))
            case SensorId.SCHA63T
                objSensors{i} = simulateImu(refTraj, 'SensorParameters\Scha63TK03.csv', config.sensorsToSimulate(i));
            case SensorId.BMP384
                objSensors{i} = simulateBarometer(refTraj, 'SensorParameters\BMP384.csv', config.sensorsToSimulate(i), deltaTemp, deltaPressure);
            case SensorId.ICM20789IMU1
                objSensors{i} = simulateImu(refTraj, 'SensorParameters\Icm20789Imu.csv', config.sensorsToSimulate(i));
            case SensorId.ICM20789IMU2
                objSensors{i} = simulateImu(refTraj, 'SensorParameters\Icm20789Imu.csv', config.sensorsToSimulate(i));
            case SensorId.ICM20789BARO1
                objSensors{i} = simulateBarometer(refTraj, 'SensorParameters\ICM20789Baro.csv', config.sensorsToSimulate(i), deltaTemp, deltaPressure);
            case SensorId.ICM20789BARO2
                objSensors{i} = simulateBarometer(refTraj, 'SensorParameters\ICM20789Baro.csv', config.sensorsToSimulate(i), deltaTemp, deltaPressure);
            case SensorId.MMC5983
                objSensors{i} = simulateMagnetometer(refTraj, 'SensorParameters\MMC5983.csv', config.sensorsToSimulate(i));
            case SensorId.BMM150X1
                objSensors{i} = simulateMagnetometer(refTraj, 'SensorParameters\Bmm150.csv', config.sensorsToSimulate(i));
            case SensorId.BMM150X2
                objSensors{i} = simulateMagnetometer(refTraj, 'SensorParameters\Bmm150.csv', config.sensorsToSimulate(i));
            case SensorId.BMM350
                objSensors{i} = simulateMagnetometer(refTraj, 'SensorParameters\Bmm350.csv', config.sensorsToSimulate(i));
            case SensorId.LIS3MDL
                objSensors{i} = simulateMagnetometer(refTraj, 'SensorParameters\Lis3mdl.csv', config.sensorsToSimulate(i));
            case SensorId.ASM330
                objSensors{i} = simulateImu(refTraj, 'SensorParameters\Asm330.csv', config.sensorsToSimulate(i));
            case SensorId.BMI270
                objSensors{i} = simulateImu(refTraj, 'SensorParameters\Bmi270.csv', config.sensorsToSimulate(i));
            case SensorId.LPS22
                objSensors{i} = simulateBarometer(refTraj, 'SensorParameters\Lps22.csv', config.sensorsToSimulate(i), deltaTemp, deltaPressure);
            case SensorId.ICP20100
                objSensors{i} = simulateBarometer(refTraj, 'SensorParameters\Icp20100.csv', config.sensorsToSimulate(i), deltaTemp, deltaPressure);
            otherwise
                assert(false, "Unknown sensor ID.");
        end
        
        if config.simulateFailures(i)
            failureConfig = config.failureConfig{i};

            for j=1:1:length(failureConfig)
                signalIndex = failureConfig(j).GetSignalIndex();
                assert(signalIndex >= 1 && signalIndex <= size(objSensors{i}.signal, 1));
                objSensors{i}.signal(signalIndex, :) = objSensors{i}.signal(signalIndex, :) + simulateSignalFailure(failureConfig(j), objSensors{i}.time);
            end
        end
    end
end

