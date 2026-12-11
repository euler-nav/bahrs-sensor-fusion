%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

clear; clc;

%% Test case 6

% Input 1
phi_1 = pi/2 + 0.1;
theta_1 = pi/2 - 0.01;

phi_2 = -pi + 0.1;
theta_2 = -pi/2 + 0.01;

val_1 = atan2(sin(theta_1), cos(phi_1) * cos(theta_1));
val_2 = atan2(sin(theta_2), cos(phi_2) * cos(theta_2));

delta_theta = val_2 - val_1;
delta_theta_cast = mod(delta_theta + pi, 2 * pi) - pi;

fprintf('Theta 1: %f   Theta 2: %f \n', val_1, val_2);
fprintf('%3.9f\n', delta_theta_cast)
disp(abs(delta_theta) > pi);
fprintf('Expected pitch 2: %f \n', val_1 + delta_theta_cast);

% Input 2
phi_1 = pi - 0.05;
theta_1 = pi/2 - 0.01;

phi_2 = -pi/2 + 0.1;
theta_2 = -pi/2 + 0.01;

val_1 = atan2(sin(theta_1), cos(phi_1) * cos(theta_1));
val_2 = atan2(sin(theta_2), cos(phi_2) * cos(theta_2));

delta_theta = val_2 - val_1;
delta_theta_cast = mod(delta_theta + pi, 2 * pi) - pi;

fprintf('Theta 1: %f   Theta 2: %f \n', val_1, val_2);
fprintf('%3.9f\n', delta_theta_cast)
disp(abs(delta_theta) > pi);
fprintf('Expected pitch 2: %f \n', val_1 + delta_theta_cast);

% Input 3
phi_1 = 2 * pi/3;
theta_1 = -pi/2 + 0.1;

phi_2 = -2 * pi/3;
theta_2 = pi/2 - 0.1;

val_1 = atan2(sin(theta_1), cos(phi_1) * cos(theta_1));
val_2 = atan2(sin(theta_2), cos(phi_2) * cos(theta_2));

delta_theta = val_2 - val_1;
delta_theta_cast = mod(delta_theta + pi, 2 * pi) - pi;

fprintf('Theta 1: %f   Theta 2: %f \n', val_1, val_2);
fprintf('%3.9f\n', delta_theta_cast)
disp(abs(delta_theta) > pi);
fprintf('Expected pitch 2: %f \n', val_1 + delta_theta_cast);

% Input 4
phi_1 = pi/2 + 0.2;
theta_1 = -pi/2 + 0.25;

phi_2 = -pi/2 - 0.35;
theta_2 = pi/2 - 0.25;

val_1 = atan2(sin(theta_1), cos(phi_1) * cos(theta_1));
val_2 = atan2(sin(theta_2), cos(phi_2) * cos(theta_2));

delta_theta = val_2 - val_1;
delta_theta_cast = mod(delta_theta + pi, 2 * pi) - pi;

fprintf('Theta 1: %f   Theta 2: %f \n', val_1, val_2);
fprintf('%3.9f\n', delta_theta_cast)
disp(abs(delta_theta) > pi);
fprintf('Expected pitch 2: %f \n', val_1 + delta_theta_cast);
