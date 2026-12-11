%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function output = importVerticalChannelMonitorOutputFile(filename)
    VariableNames = {"DetectionStatusHeight", "DetectionStatusVelocityDown",...
                     "IsolationStatusHeight", "IsolationStatusVelocityDown",...
                     "DecisionVariableHeight", "DecisionVariableVelocityDown",...
                     "DecisionVariableLowpassHeight", "DecisionVariableLowpassVelocityDown",...
                     "IsolatedSensorHeight", "IsolatedSensorVelocityDown"}; %#ok<CLARRSTR>

    importedData = importdata(filename, ';', 1);

    for i=1:1:length(VariableNames)
        output.(VariableNames{i}) = importedData.data(:, i);
    end
end