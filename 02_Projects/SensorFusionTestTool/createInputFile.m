%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function createInputFile(objSensors, objConfig)
%createInputFile Summary of this function goes here
%   Detailed explanation goes here

    allTimes = [];
    sensorIdsArray = [];

    for i=1:1:length(objConfig.sensorsToSimulate)
        allTimes = [allTimes, objSensors{i}.time];
        sensorIdsArray = [sensorIdsArray, repmat(objConfig.sensorsToSimulate(i), 1, length(objSensors{i}.time))];
    end

    [~, indPerm] = sort(allTimes);

    nextIndexInArray = ones(length(objConfig.sensorsToSimulate), 1);
    idMap = SensorIdMap(objConfig.sensorsToSimulate);

    if objConfig.useMexFuntionWriteInputFile
        idMapRaw = idMap.GetIdMap();
        WriteInputFile(objConfig.inputFileName, objSensors, sensorIdsArray, uint32(indPerm), uint8(idMapRaw));
    else
        fileId = fopen(objConfig.inputFileName, 'w');

        if fileId ~= -1
            for i=1:1:length(indPerm)
                sensorId = sensorIdsArray(indPerm(i));
                indexInObjSensors = idMap.GetIndex(sensorId);
                indexInArray = nextIndexInArray(indexInObjSensors);
                timeUs = uint64(objSensors{indexInObjSensors}.time(indexInArray) * 1e6);

                switch(sensorId)
                    case {SensorId.SCHA63T, SensorId.BMI270, SensorId.ASM330}
                        fprintf(fileId, '%d;%d;%1.8e;%1.8e;%1.8e;%1.8e;%1.8e;%1.8e;\n', timeUs, sensorId,...
                                                                                        objSensors{indexInObjSensors}.signal(1, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(2, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(3, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(4, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(5, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(6, indexInArray));
                    case SensorId.ICM20789IMU1
                        fprintf(fileId, '%d;%d;%1.8e;%1.8e;%1.8e;%1.8e;%1.8e;%1.8e;\n', timeUs, sensorId,...
                                                                                        objSensors{indexInObjSensors}.signal(1, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(2, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(3, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(4, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(5, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(6, indexInArray));
                    case SensorId.ICM20789IMU2
                        fprintf(fileId, '%d;%d;%1.8e;%1.8e;%1.8e;%1.8e;%1.8e;%1.8e;\n', timeUs, sensorId,...
                                                                                        objSensors{indexInObjSensors}.signal(1, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(2, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(3, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(4, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(5, indexInArray),...
                                                                                        objSensors{indexInObjSensors}.signal(6, indexInArray));
                    case {SensorId.BMP384, SensorId.ICP20100, SensorId.LPS22}
                        fprintf(fileId, '%d;%d;%1.8e;\n', timeUs, sensorId,...
                                                          objSensors{indexInObjSensors}.signal(1, indexInArray));
                    case SensorId.ICM20789BARO1
                        fprintf(fileId, '%d;%d;%1.8e;\n', timeUs, sensorId,...
                                                          objSensors{indexInObjSensors}.signal(1, indexInArray));
                    case SensorId.ICM20789BARO2
                        fprintf(fileId, '%d;%d;%1.8e;\n', timeUs, sensorId,...
                                                          objSensors{indexInObjSensors}.signal(1, indexInArray));
                    case {SensorId.BMM150X1, SensorId.BMM150X2, SensorId.MMC5983, SensorId.BMM350, SensorId.LIS3MDL}
                        fprintf(fileId, '%d;%d;%1.8e;%1.8e;%1.8e;\n', timeUs, sensorId,...
                                                                      objSensors{indexInObjSensors}.signal(1, indexInArray),...
                                                                      objSensors{indexInObjSensors}.signal(2, indexInArray),...
                                                                      objSensors{indexInObjSensors}.signal(3, indexInArray));
                    otherwise
                        fclose(fileId);
                        error('createInputFile:UnsupportedSensorId', 'Unsupported sensor ID %d', sensorId);
                end

                nextIndexInArray(indexInObjSensors) = nextIndexInArray(indexInObjSensors) + 1;
            end

            fclose(fileId);
        else
            error('Failed to open file to write input to!');
        end
    end
end

