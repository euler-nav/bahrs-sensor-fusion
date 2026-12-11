%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function failureSignal = simulateSignalFailure(failureConfig, time)
    failureSignal = zeros(1, length(time));
    mask = time >= failureConfig.GetStartTime() & time <= failureConfig.GetEndTime();
    
    if failureConfig.GetFailureType() == "bias"
        failureSignal(mask) = failureConfig.GetFailureMagnitude();
    elseif failureConfig.GetFailureType() == "ramp"
        timeTmp = time(mask);
        failureSignal(mask) = failureConfig.GetFailureMagnitude() * (timeTmp - timeTmp(1));
    else
        % do nothing
    end
end

