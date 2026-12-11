%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function evaluateAttitudeMonitorResults(simOutput)
%evaluateAttitudeMonitorResults Summary of this function goes here
%   Detailed explanation goes here

    signalNames = {"Roll", "Pitch"}; %#ok<CLARRSTR>
    outputDataList = {"DetectionStatus", "IsolationStatus", "DecisionVariable", "DecisionVariableLowpass", "IsolatedSensor"}; %#ok<CLARRSTR>
    
    %% Plot FDI information
    
    plotMonitorResults(simOutput, outputDataList, signalNames);

end

