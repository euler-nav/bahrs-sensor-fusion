%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [M] = axesMisalignmentMatrix(errorParams)
%axesMisalignmentMatrix Summary of this function goes here
%   Detailed explanation goes here

    m = -errorParams.Misalignment + (2 * errorParams.Misalignment) * rand(6, 1);
    
    M = zeros(3, 3);
    
    psi_x = m(1);
    theta_x = m(2);
    phi_y = m(3);
    psi_y = m(4);
    phi_z = m(5);
    theta_z = m(6);

    M(1, 1) = cos(psi_x) * cos(theta_x);
    M(2, 1) = sin(psi_x) * cos(theta_x);
    M(3, 1) = -sin(theta_x);

    M(1, 2) = -cos(phi_y) * sin(psi_y);
    M(2, 2) = cos(phi_y) * cos(psi_y);
    M(3, 2) = sin(phi_y);

    M(1, 3) = cos(phi_z) * sin(theta_z);
    M(2, 3) = -sin(phi_z);
    M(3, 3) = cos(phi_z) * cos(theta_z);
end

