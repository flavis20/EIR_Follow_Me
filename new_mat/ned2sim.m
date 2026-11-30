function [T_sim, tau_sim] = ned2sim(T_ned, tau_ned)
P = [0  1  0;
    1  0  0;
    0  0 -1];

T_sim   = T_ned;
tau_sim = P' * tau_ned;
end