%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function objErrorParams = importImuParameters(filename)
    % Parse IMU parameter CSV with per-axis White Noise and Bias Instability.
    % Expected columns:
    %   1: Offset (scalar)
    %   2: ScaleFactor (scalar)
    %   3: Misalignment (scalar)
    %   4-6: White Noise X, Y, Z (per-axis)
    %   7-9: Bias Instability X, Y, Z (per-axis)
    %   10: Rate (scalar)

    importedData = importdata(filename, ';', 1);

    for j=1:1:2
        sensorType = erase(importedData.textdata{j + 1, 1}, ' ');

        % Scalar parameters
        objErrorParams.(sensorType).Offset = importedData.data(j, 1);
        objErrorParams.(sensorType).ScaleFactor = importedData.data(j, 2);
        objErrorParams.(sensorType).Misalignment = importedData.data(j, 3);
        objErrorParams.(sensorType).Rate = importedData.data(j, 10);

        % Per-axis noise parameters as column vectors
        objErrorParams.(sensorType).WhiteNoise = [importedData.data(j, 4); 
                                                   importedData.data(j, 5); 
                                                   importedData.data(j, 6)];
        objErrorParams.(sensorType).BiasInstability = [importedData.data(j, 7); 
                                                        importedData.data(j, 8); 
                                                        importedData.data(j, 9)];
    end
end