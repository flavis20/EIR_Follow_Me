function [p_ned, dp_ned, R_ned, Omega_ned] = sim2ned(p_sim, dp_sim, R_sim, Omega_sim)
P = [0  1  0;
    1  0  0;
    0  0 -1];

p_ned     = P * p_sim;
dp_ned    = P * dp_sim;
R_ned     = P * R_sim * P';
Omega_ned = P * (R_sim' * Omega_sim);
end