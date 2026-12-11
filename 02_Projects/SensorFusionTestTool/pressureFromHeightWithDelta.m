%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [pressure] = pressureFromHeightWithDelta(heightAboveMsl, pressureOffset, temperatureOffset)
%pressureFromHeight Derive pressure from altitude.
%   Note that idealy the input should be altitude above mean sea level.
%   The function is valid for heights between -2000 and 11000 meters.
    beta = -6.5e-3;
    r = 6356766;
    R = 287.05287;
    p_ref = 1.01325e5;
    T_ref = 288.15;
    gamma_0 = 9.80665;
    
    H_G = r * heightAboveMsl ./ (r + heightAboveMsl);
    
    pressure = (p_ref + pressureOffset) * ((1 + beta / ( T_ref + temperatureOffset) * H_G) .^(-gamma_0 / (beta * R)));
end

