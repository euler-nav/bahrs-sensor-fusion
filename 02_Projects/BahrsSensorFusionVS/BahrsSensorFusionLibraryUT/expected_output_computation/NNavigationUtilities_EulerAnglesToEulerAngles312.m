%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

clear;

[roll, pitch, yaw] = euler312FromEuler(pi/3, pi/6, pi/4);
fprintf('\n %3.6f %3.6f %3.6f\n', roll, pitch, yaw);

[roll, pitch, yaw] = euler312FromEuler(-pi/3, -pi/6, -pi/4);
fprintf('\n %3.6f %3.6f %3.6f\n', roll, pitch, yaw);

[roll, pitch, yaw] = euler312FromEuler(pi, pi/4, 2 * pi/3);
fprintf('\n %3.6f %3.6f %3.6f\n', roll, pitch, yaw);

[roll, pitch, yaw] = euler312FromEuler(pi/3, pi/2, -pi/6);
fprintf('\n %3.6f %3.6f %3.6f\n', roll, pitch, yaw);

[roll, pitch, yaw] = euler312FromEuler(-pi/4, -pi/2, -3 * pi/4);
fprintf('\n %3.6f %3.6f %3.6f\n', roll, pitch, yaw);

[roll, pitch, yaw] = euler312FromEuler(-2 * pi/3, pi/2, -pi);
fprintf('\n %3.6f %3.6f %3.6f\n', roll, pitch, yaw);

[roll, pitch, yaw] = euler312FromEuler(5 * pi/4, -pi/2, -4 * pi/3);
fprintf('\n %3.6f %3.6f %3.6f\n', roll, pitch, yaw);

function [roll_312, pitch_312, yaw_312] = euler312FromEuler(roll, pitch, yaw)
    roll_312 = asin(sin(roll) * cos(pitch));
    pitch_312 = atan2(sin(pitch), cos(roll) * cos(pitch));
    yaw_312 = atan2( -sin(roll) * sin(pitch) * cos(yaw) + cos(roll) * sin(yaw), sin(roll) * sin(pitch) * sin(yaw) + cos(roll) * cos(yaw));
end