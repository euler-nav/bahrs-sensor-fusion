%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function output = importMagneticHeadingOutputFile(filename)
    VariableNames = {"Valid", "TimeUs", "MagneticHeading"}; %#ok<CLARRSTR>

    importedData = importdata(filename, ';', 1);

    if isstruct(importedData)
        if isfield(importedData, 'data')
            aoData = importedData.data;
        else
            error("File %s has no numeric data section.", filename);
        end
    elseif isnumeric(importedData)
        aoData = importedData;
    else
        error("Unexpected data format while reading %s.", filename);
    end

    if isempty(aoData)
        error("No magnetic heading data found in %s.", filename);
    end

    if size(aoData, 2) < length(VariableNames)
        error("Invalid magnetic heading file %s: expected at least %d columns, got %d.", filename, length(VariableNames), size(aoData, 2));
    end

    for i=1:1:length(VariableNames)
        output.(VariableNames{i}) = aoData(:, i);
    end
end