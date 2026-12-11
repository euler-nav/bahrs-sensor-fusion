%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function output = importAttitudeMonitorOutputFile(filename)
    VariableNames = {"DetectionStatusRoll", "DetectionStatusPitch",...
                     "IsolationStatusRoll", "IsolationStatusPitch",...
                     "DecisionVariableRoll", "DecisionVariablePitch",...
                     "DecisionVariableLowpassRoll", "DecisionVariableLowpassPitch",...
                     "IsolatedSensorRoll", "IsolatedSensorPitch"}; %#ok<CLARRSTR>

    importedData = importdata(filename, ';', 1);

    for i=1:1:length(VariableNames)
        output.(VariableNames{i}) = importedData.data(:, i);
    end
end