%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function evaluateBaroMonitorResults(simOutput)
%evaluateImuMonitorResults Summary of this function goes here
%   Detailed explanation goes here

    signalNames = { "Pressure" }; %#ok<STRSCALR,*CLARRSTR>
    outputDataList = {"DetectionStatus", "IsolationStatus", "DecisionVariable", "DecisionVariableLowpass", "IsolatedSensor"};
    
    %% Plot FDI information
    
    plotMonitorResults(simOutput, outputDataList, signalNames);
end

