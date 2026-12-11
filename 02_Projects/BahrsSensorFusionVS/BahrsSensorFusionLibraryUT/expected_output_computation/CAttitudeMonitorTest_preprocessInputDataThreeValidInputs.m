%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

clear; clc;

%% Test case 6

% Input 1
phi_1 = pi/2 + 0.1;
theta_1 = pi/2 - 0.01;

phi_2 = -pi + 0.1;
theta_2 = -pi/2 + 0.01;

phi_3 = pi/2;
theta_3 = pi/2 - 0.03;

val_1 = atan2(sin(theta_1), cos(phi_1) * cos(theta_1));
val_2 = atan2(sin(theta_2), cos(phi_2) * cos(theta_2));
val_3 = atan2(sin(theta_3), cos(phi_3) * cos(theta_3));

delta_theta_1 = val_2 - val_1;
delta_theta_cast_1 = mod(delta_theta_1 + pi, 2 * pi) - pi;

delta_theta_2 = val_3 - val_1;
delta_theta_cast_2 = mod(delta_theta_2 + pi, 2 * pi) - pi;

fprintf('Theta 1: %f   Theta 2: %f   Theta 3: %f\n', val_1, val_2, val_3);
fprintf('Delta 1: %f   Delta 2: %f \n', delta_theta_cast_1, delta_theta_cast_2);
disp(abs(delta_theta_1) > pi);
disp(abs(delta_theta_2) > pi);
fprintf('Expected pitch 2: %f \n', val_1 + delta_theta_cast_1);
fprintf('Expected pitch 3: %f \n', val_1 + delta_theta_cast_2);

% Input 2
phi_1 = -pi/2;
theta_1 = pi/2 - 0.01;

phi_2 = -pi/2 + 0.1;
theta_2 = -pi/2 + 0.01;

phi_3 = pi/2 + 0.5;
theta_3 = -pi/2 + 0.02;

val_1 = atan2(sin(theta_1), cos(phi_1) * cos(theta_1));
val_2 = atan2(sin(theta_2), cos(phi_2) * cos(theta_2));
val_3 = atan2(sin(theta_3), cos(phi_3) * cos(theta_3));

delta_theta_1 = val_2 - val_1;
delta_theta_cast_1 = mod(delta_theta_1 + pi, 2 * pi) - pi;

delta_theta_2 = val_3 - val_1;
delta_theta_cast_2 = mod(delta_theta_2 + pi, 2 * pi) - pi;

fprintf('Theta 1: %f   Theta 2: %f   Theta 3: %f\n', val_1, val_2, val_3);
fprintf('Delta 1: %f   Delta 2: %f \n', delta_theta_cast_1, delta_theta_cast_2);
disp(abs(delta_theta_1) > pi);
disp(abs(delta_theta_2) > pi);
fprintf('Expected pitch 2: %f \n', val_1 + delta_theta_cast_1);
fprintf('Expected pitch 3: %f \n', val_1 + delta_theta_cast_2);

% Input 3
phi_1 = pi/3 + 0.05;
theta_1 = pi/2 - 0.015;

phi_2 = -2 * pi/3 - 0.1;
theta_2 = -pi/2 + 0.02;

phi_3 = -2 * pi/3 - 0.07;
theta_3 = -pi/2 + 0.04;

val_1 = atan2(sin(theta_1), cos(phi_1) * cos(theta_1));
val_2 = atan2(sin(theta_2), cos(phi_2) * cos(theta_2));
val_3 = atan2(sin(theta_3), cos(phi_3) * cos(theta_3));

delta_theta_1 = val_2 - val_1;
delta_theta_cast_1 = mod(delta_theta_1 + pi, 2 * pi) - pi;

delta_theta_2 = val_3 - val_1;
delta_theta_cast_2 = mod(delta_theta_2 + pi, 2 * pi) - pi;

fprintf('Theta 1: %f   Theta 2: %f   Theta 3: %f\n', val_1, val_2, val_3);
fprintf('Delta 1: %f   Delta 2: %f \n', delta_theta_cast_1, delta_theta_cast_2);
disp(abs(delta_theta_1) > pi);
disp(abs(delta_theta_2) > pi);
fprintf('Expected pitch 2: %f \n', val_1 + delta_theta_cast_1);
fprintf('Expected pitch 3: %f \n', val_1 + delta_theta_cast_2);

% Input 4
phi_1 = -pi/4 - 0.07;
theta_1 = -pi/2 + 0.15;

phi_2 = 3 * pi/4;
theta_2 = pi/2 - 0.15;

phi_3 = 3 * pi/4 + 0.05;
theta_3 = pi/2 - 0.2;

val_1 = atan2(sin(theta_1), cos(phi_1) * cos(theta_1));
val_2 = atan2(sin(theta_2), cos(phi_2) * cos(theta_2));
val_3 = atan2(sin(theta_3), cos(phi_3) * cos(theta_3));

delta_theta_1 = val_2 - val_1;
delta_theta_cast_1 = mod(delta_theta_1 + pi, 2 * pi) - pi;

delta_theta_2 = val_3 - val_1;
delta_theta_cast_2 = mod(delta_theta_2 + pi, 2 * pi) - pi;

fprintf('Theta 1: %f   Theta 2: %f   Theta 3: %f\n', val_1, val_2, val_3);
fprintf('Delta 1: %f   Delta 2: %f \n', delta_theta_cast_1, delta_theta_cast_2);
disp(abs(delta_theta_1) > pi);
disp(abs(delta_theta_2) > pi);
fprintf('Expected pitch 2: %f \n', val_1 + delta_theta_cast_1);
fprintf('Expected pitch 3: %f \n', val_1 + delta_theta_cast_2);
