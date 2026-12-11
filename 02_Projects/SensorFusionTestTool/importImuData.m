%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function output = importImuData (filename)

% Define the mapping between field names and column headers
columnNames = {'timestamp', 'timestamp_sample', 'device_id', 'x', 'y', 'z', 'temperature', 'error_count', 'clip_counter[0]', 'clip_counter[1]', 'clip_counter[2]', 'samples'}; %#ok<CLARRSTR>
fieldNames = {'timestamp', 'timestamp_sample', 'device_id', 'x', 'y', 'z', 'temperature', 'error_count', 'clip_counter_0', 'clip_counter_1', 'clip_counter_2', 'samples'};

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

