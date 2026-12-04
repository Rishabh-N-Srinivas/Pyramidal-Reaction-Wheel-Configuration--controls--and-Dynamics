function [qDot,bodyRateDot,alphaWheel,Hbody] = attitude_dynamics( ...
    q,bodyRate,wheelSpeed,current,tauExternal,P)
%ATTITUDE_DYNAMICS Spacecraft body equations coupled to Simulink motor blocks.
%#codegen
% Inputs are columns: q(4), bodyRate(3), wheelSpeed(4), current(4), torque(3).
% P contains only fixed-size numeric fields from attitude_setup.
%
% Quaternion: scalar-first Hamilton, BODY TO INERTIAL, vI = R(q)*vB.
% Wheel speeds are relative to their motor housings, in rad/s.
% J_locked is the full assembly inertia with the rotors locked, at total COM.
% J_effective = J_locked - G*diag(Jwheel)*G'.
%
% The FOUR motor State-Space blocks integrate their own theta/Omega/current.
% This function integrates none of those states. Feed alphaWheel(j) back as
% input 2 of motor j, whose B matrix is [B_voltage,[0;-1;0]]. Consequently:
%   OmegaDot = (Kt.*current-damping.*Omega)./Jwheel - G'*bodyRateDot.
% Integrate qDot/bodyRateDot in separate Simulink Integrator blocks.

    q = q/norm(q);
    h = P.Jwheel.*wheelSpeed;
    Hbody = P.J_locked*bodyRate+P.G*h;
    axialTorque = P.Kt.*current-P.damping.*wheelSpeed;
    bodyRateDot = P.J_effective\( ...
        tauExternal-cross(bodyRate,Hbody)-P.G*axialTorque);
    alphaWheel = P.G'*bodyRateDot;
    qDot = 0.5*[-dot(q(2:4),bodyRate); ...
        q(1)*bodyRate+cross(q(2:4),bodyRate)];
end
