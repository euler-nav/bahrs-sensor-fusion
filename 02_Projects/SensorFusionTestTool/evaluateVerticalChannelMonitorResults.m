%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function evaluateVerticalChannelMonitorResults(simOutput)
%evaluateVerticalChannelMonitorResults Summary of this function goes here
%   Detailed explanation goes here

    signalNames = {"Height", "VelocityDown"}; %#ok<CLARRSTR>
    outputDataList = {"DetectionStatus", "IsolationStatus", "DecisionVariable", "DecisionVariableLowpass", "IsolatedSensor"}; %#ok<CLARRSTR>
    
    %% Plot FDI information
    
    plotMonitorResults(simOutput, outputDataList, signalNames);

end

