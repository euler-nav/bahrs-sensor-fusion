%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function plotMonitorResults(simOutput, dataList, signalNames)
%plotMonitorResults Summary of this function goes here
%   Detailed explanation goes here

    for i=1:1:length(dataList)
        figure;
        for j=1:1:length(signalNames)
            subplot(length(signalNames), 1, j);
            plot(simOutput.(strcat(dataList{i}, signalNames{j})));
            ylabel(signalNames{j});
            if j == 1
                title(dataList{i});
            elseif j == length(length(signalNames))
                xlabel('Epoch number');
            end
        end
    end
end

