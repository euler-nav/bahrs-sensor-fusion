%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function evaluateMagneticHeadingFilterResults(simOutput, refTraj, varargin)
%evaluateMagneticHeadingFilterResults Evaluate magnetic heading filter results
%   evaluateMagneticHeadingFilterResults(simOutput, refTraj) plots a single heading comparison.
%   evaluateMagneticHeadingFilterResults(simOutput, refTraj, filterIndex) includes filter index in title.
%   
%   Parameters:
%   - simOutput: output data structure with fields Valid, TimeUs, MagneticHeading
%   - refTraj: reference trajectory structure
%   - varargin{1} (optional): filter index for labeling (1-3 for system simulation)

    % Parse optional filter index for labeling
    filterIndex = [];
    if nargin > 2
        filterIndex = varargin{1};
    end


    fieldNames = fieldnames(simOutput);
    
    for i=1:1:length(fieldNames)
        simOutputMasked.(fieldNames{i}) = simOutput.(fieldNames{i})(simOutput.Valid == 1, :);
    end
    
    timeMasked = 1e-6 * simOutputMasked.TimeUs;
    
    %% Plot heading
    eulerRef = lib_quatToEulerV(refTraj.ATT_q_nb);
    eulerRef(eulerRef < 0) = eulerRef(eulerRef < 0) + 2 * pi; 
    
    figure;
    plot(refTraj.time, eulerRef(3, :));
    hold on;
    plot(timeMasked, simOutputMasked.MagneticHeading);
    grid on;

    % Set title with optional filter index
    if isempty(filterIndex)
        titleStr = 'Magnetic heading, [rad]';
    else
        titleStr = sprintf('Magnetic heading filter %d, [rad]', filterIndex);
    end

    title(titleStr);
    xlabel('Time, [s]');
    legend('Reference true heading', 'Estimated magnetic heading');

end

