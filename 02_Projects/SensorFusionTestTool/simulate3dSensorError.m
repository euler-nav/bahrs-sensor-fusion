%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [simSignal] = simulate3dSensorError(idealSignal, errorParams, deltaTime)
%simulate3dSensorError Apply 3D error model with per-axis or scalar noise terms.
%   Handles both per-axis (3x1 vector) and scalar noise parameters.
%   For IMU: errorParams.WhiteNoise and BiasInstability are 3x1 vectors.
%   For magnetometer: errorParams.WhiteNoise and BiasInstability are scalars.

    % Simulate offset-like errors
    offset = -errorParams.Offset + (2 * errorParams.Offset) * rand(3, 1);
    scaleFactorError = -errorParams.ScaleFactor + (2 * errorParams.ScaleFactor) * rand(3, 1);
    M = axesMisalignmentMatrix(errorParams);
    M_inv = M^-1;

    % Simulate noise-like errors
    whiteNoise = [randn(1, length(idealSignal));
                  randn(1, length(idealSignal));
                  randn(1, length(idealSignal))];
 
    % Apply per-axis or scalar white noise scaling (works for both vector and scalar noise params)
    whiteNoise = (1 / sqrt(deltaTime)) * (errorParams.WhiteNoise .* whiteNoise);

    % Handle both scalar (magnetometer) and per-axis (IMU) bias instability
    biasInstability = errorParams.BiasInstability;

    if numel(biasInstability) == 1
        % Scalar case: replicate for all 3 axes
        biasInstability = repmat(biasInstability, 3, 1);
    end

    % Generate pink noise with per-axis bias instability values
    pinkNoise = [lib_generatePinkNoise4(length(whiteNoise), biasInstability(1), deltaTime);
                 lib_generatePinkNoise4(length(whiteNoise), biasInstability(2), deltaTime);
                 lib_generatePinkNoise4(length(whiteNoise), biasInstability(3), deltaTime)];

    % Apply the errors to the true signal
    simSignal = (eye(3) - diag(scaleFactorError)) * ((M_inv * idealSignal - offset) - whiteNoise - pinkNoise);
end

