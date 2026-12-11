%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function output = importImuMonitorOutputFile(filename)
    VariableNames = {"DetectionStatusSpecificForceX", "DetectionStatusSpecificForceY", "DetectionStatusSpecificForceZ", "DetectionStatusAngularRateX", "DetectionStatusAngularRateY", "DetectionStatusAngularRateZ", "IsolationStatusSpecificForceX", "IsolationStatusSpecificForceY", "IsolationStatusSpecificForceZ", "IsolationStatusAngularRateX", "IsolationStatusAngularRateY", "IsolationStatusAngularRateZ", "DecisionVariableSpecificForceX", "DecisionVariableSpecificForceY", "DecisionVariableSpecificForceZ", "DecisionVariableAngularRateX", "DecisionVariableAngularRateY", "DecisionVariableAngularRateZ", "DecisionVariableLowpassSpecificForceX", "DecisionVariableLowpassSpecificForceY", "DecisionVariableLowpassSpecificForceZ", "DecisionVariableLowpassAngularRateX", "DecisionVariableLowpassAngularRateY", "DecisionVariableLowpassAngularRateZ", "IsolatedSensorSpecificForceX", "IsolatedSensorSpecificForceY", "IsolatedSensorSpecificForceZ", "IsolatedSensorAngularRateX", "IsolatedSensorAngularRateY", "IsolatedSensorAngularRateZ"}; %#ok<CLARRSTR>

    importedData = importdata(filename, ';', 1);

    for i=1:1:length(VariableNames)
        output.(VariableNames{i}) = importedData.data(:, i);
    end
end