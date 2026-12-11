%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function objErrorParams = importBarometerParameters(filename)
    VariableNames = {"Offset", "WhiteNoise", "Rate"}; %#ok<CLARRSTR>

    importedData = importdata(filename, ';', 1);

    for i=1:1:length(VariableNames)
       objErrorParams.(VariableNames{i}) = importedData.data(1, i);
    end
end
