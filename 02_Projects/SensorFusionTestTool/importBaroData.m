%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function output = importBaroData (filename)

% Define the mapping between field names and column headers
columnNames = {'timestamp', 'timestamp_sample', 'device_id', 'pressure', 'temperature', 'error_count'}; %#ok<CLARRSTR>
fieldNames = {'timestamp', 'timestamp_sample', 'device_id', 'pressure', 'temperature', 'error_count'};

assert(length(fieldNames) == length(columnNames));

importedData = importdata(filename, ',', 1);

% Map the imported data to the output structure
output = struct();

for i = 1:length(importedData.colheaders)
    column_header = importedData.colheaders{i};
    [result, ind] = ismember(column_header, columnNames);
    if result
        output.(fieldNames{ind}) = importedData.data(:, i)';
    end
end

end

