%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [q3] = lib_quatMultV(q1, q2)
    if all(size(q1) == size(q2))
        q3 = zeros(size(q1));
        q3(1, :) = q1(1, :) .* q2(1, :) - dot(q1(2:4, :), q2(2:4, :));
        q3(2:4, :) = q1(1, :) .* q2(2:4, :) + q2(1, :) .* q1(2:4, :) + cross(q1(2:4, :), q2(2:4, :));
    else
        error('lib_quatMultV: quaternions of different size!');
    end
end

