function [T_sim, tau_sim] = ned2sim(T_ned, tau_ned)
% NED2SIM Converts the controller outputs (thrust, body torque in FRD) to the
% CoppeliaSim body frame. Thrust is a scalar along the body axis, so it is unchanged.
P = [0  1  0;
     1  0  0;
     0  0 -1];

T_sim   = T_ned;
tau_sim = P' * tau_ned;
end
