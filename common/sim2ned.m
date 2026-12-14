function [p_ned, dp_ned, R_ned, Omega_ned] = sim2ned(p_sim, dp_sim, R_sim, Omega_sim)
% SIM2NED Converts a rigid-body state from the CoppeliaSim frames to NED / body FRD.
%   p_sim, dp_sim : position / velocity in the CoppeliaSim world frame
%   R_sim         : body -> world rotation in CoppeliaSim
%   Omega_sim     : angular velocity in the CoppeliaSim world frame
%
% P swaps X/Y and flips Z, mapping the simulator axes onto North-East-Down.
P = [0  1  0;
     1  0  0;
     0  0 -1];

p_ned     = P * p_sim;
dp_ned    = P * dp_sim;
R_ned     = P * R_sim * P';
Omega_ned = P * (R_sim' * Omega_sim);   % world -> body, then simulator body -> FRD
end
