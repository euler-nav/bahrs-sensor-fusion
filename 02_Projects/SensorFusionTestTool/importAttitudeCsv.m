%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function output = importAttitudeCsv (filename)

% Define the mapping between field names and column headers
columnNames = {'timestamp', 'timestamp_sample', 'q[0]', 'q[1]', 'q[2]', 'q[3]', 'delta_q_reset[0]', 'delta_q_reset[1]', 'delta_q_reset[2]', 'delta_q_reset[3]', 'quat_reset_counter'}; %#ok<CLARRSTR>
fieldNames = {'timestamp', 'timestamp_sample', 'q_0', 'q_1', 'q_2', 'q_3', 'delta_q_reset_0', 'delta_q_reset_1', 'delta_q_reset_2', 'delta_q_reset_3', 'quat_reset_counter'};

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

