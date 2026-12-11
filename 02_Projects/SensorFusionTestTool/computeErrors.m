%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function [objError] = computeErrors(simTime, simOutput, refTraj)
%computeErrors Summary of this function goes here
%   Detailed explanation goes here

    refHeight = interp1(refTraj.time, refTraj.POS_h, simTime);
    objError.Height = refHeight - simOutput.Height;
    
    refVelocityDown = interp1(refTraj.time, refTraj.VEL_e_n(3, :), simTime);
    objError.VelocityDown = refVelocityDown - simOutput.VelocityDown;

    refQuaternion = interp1(refTraj.time, refTraj.ATT_q_nb', simTime)';
    refQuaternion = refQuaternion .* (vecnorm(refQuaternion) .^-1 );
    simQuaternion = [simOutput.QuatBodyToNedW, simOutput.QuatBodyToNedX, simOutput.QuatBodyToNedY, simOutput.QuatBodyToNedZ]';
    q_nnt = lib_quatMultV(refQuaternion, [simQuaternion(1, :); -simQuaternion(2:4, :)]);
    objError.Orientation = lib_quatToEulerV(q_nnt);

end

