%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function evaluateImuMonitorResults(simOutput, simConfig, objSensors, traj)
%evaluateImuMonitorResults Summary of this function goes here
%   Detailed explanation goes here

    accelSignalNames = {"SpecificForceX", "SpecificForceY", "SpecificForceZ"}; %#ok<*CLARRSTR>
    gyroSignalNames = {"AngularRateX", "AngularRateY", "AngularRateZ"};

    outputDataList = {"DetectionStatus", "IsolationStatus", "DecisionVariable", "DecisionVariableLowpass", "IsolatedSensor"};
    
    %% Plot FDI information
    
    plotMonitorResults(simOutput, outputDataList, gyroSignalNames);
    plotMonitorResults(simOutput, outputDataList, accelSignalNames);

    %%
    assert(length(simConfig.sensorsToSimulate) == length(simConfig.simulateFailures));
    assert(length(simConfig.sensorsToSimulate) == length(simConfig.failureConfig));
    
    for i=1:1:length(simConfig.sensorsToSimulate)
        if simConfig.simulateFailures(i)
            signal_count = size(objSensors{i}.signal, 1);
            
            figure;
            
            for signal_index=1:1:signal_count
                [ref_signal, signal_name, detection_status, isolation_status] = getSignalData(objSensors{i}, signal_index, traj, simOutput);
                subplot(signal_count, 1, signal_index);
                
                mask_no_alarm = detection_status == 2;
                mask_alarm = detection_status == 3;
                mask_good_isolation = isolation_status == 2;
                mask_failed_isolation = isolation_status == 3;
                
                ind_x = 1:1:size(objSensors{i}.signal, 2);
                legend_entries = {};
                
                plot(ind_x(mask_no_alarm), ref_signal(mask_no_alarm) - objSensors{i}.signal(signal_index, mask_no_alarm), 'o');
                legend_entries{end+1} = 'No alarm';
                
                if any(mask_good_isolation)
                    hold on;
                    plot(ind_x(mask_good_isolation), ref_signal(mask_good_isolation) - objSensors{i}.signal(signal_index, mask_good_isolation), 's');
                    legend_entries{end+1} = 'Good isolation';
                end
                
                if any(mask_failed_isolation)
                    hold on;
                    plot(ind_x(mask_failed_isolation), ref_signal(mask_failed_isolation) - objSensors{i}.signal(signal_index, mask_failed_isolation), 'x');
                    legend_entries{end+1} = 'Failed isolation';
                end
                
                title(strcat('Error: ', signal_name));
                legend(legend_entries);
            end
        end
    end
end

function [ref_signal, signal_name, detection_status, isolation_status] = getSignalData(sensorData, signalIndex, traj, simOutput)
    if signalIndex == 1
        ref_signal = traj.f_b(1, :);
        signal_name = 'Specific force X';
        detection_status = simOutput.DetectionStatusSpecificForceX;
        isolation_status = simOutput.IsolationStatusSpecificForceX;
    elseif signalIndex == 2
        ref_signal = traj.f_b(2, :);
        signal_name = 'Specific force Y';
        detection_status = simOutput.DetectionStatusSpecificForceY;
        isolation_status = simOutput.IsolationStatusSpecificForceY;
    elseif signalIndex == 3
        ref_signal = traj.f_b(3, :);
        signal_name = 'Specific force Z';
        detection_status = simOutput.DetectionStatusSpecificForceZ;
        isolation_status = simOutput.IsolationStatusSpecificForceZ;
    elseif signalIndex == 4
        ref_signal = traj.ROT_ib_b(1, :);
        signal_name = 'Angular rate X';
        detection_status = simOutput.DetectionStatusAngularRateX;
        isolation_status = simOutput.IsolationStatusAngularRateX;
    elseif signalIndex == 5
        ref_signal = traj.ROT_ib_b(2, :);
        signal_name = 'Angular rate Y';
        detection_status = simOutput.DetectionStatusAngularRateY;
        isolation_status = simOutput.IsolationStatusAngularRateY;
    elseif signalIndex == 6
        ref_signal = traj.ROT_ib_b(3, :);
        signal_name = 'Angular rate Z';
        detection_status = simOutput.DetectionStatusAngularRateZ;
        isolation_status = simOutput.IsolationStatusAngularRateZ;
    else
        ref_signal = zeros(1, size(sensorData.signal, 2));
        signal_name = 'Unknown';
        detection_status = zeros(1, size(sensorData.signal, 2));
        isolation_status = zeros(1, size(sensorData.signal, 2));
        warning(strcat('getReferenceSignal: signal index ', signalIndex, ' not supported'));
    end        
end
