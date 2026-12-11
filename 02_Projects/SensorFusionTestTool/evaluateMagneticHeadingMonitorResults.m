%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function evaluateMagneticHeadingMonitorResults(simOutput)
    signalNames = {"MagneticHeading"}; %#ok<CLARRSTR>
    outputDataList = {"DetectionStatus", "IsolationStatus", "DecisionVariable", "DecisionVariableLowpass", "IsolatedSensor"}; %#ok<CLARRSTR>

    plotMonitorResults(simOutput, outputDataList, signalNames);
end