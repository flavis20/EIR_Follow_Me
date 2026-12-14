function [T, tau, e_psi] = SE3_attitude_controller(R, Omega, u_des, psi_d, dpsi_d, drone)
% SE3_ATTITUDE_CONTROLLER Geometric attitude controller (NED, body FRD),
% tilt-prioritized variant of Lee et al. (CDC 2010).
%
% Inputs:  R, Omega   - current attitude and body angular velocity
%          u_des      - desired acceleration from the CBF-filtered outer loop
%          psi_d      - desired yaw, dpsi_d - desired yaw rate
%          drone      - parameters (m, g, J, T_max, max_tilt, kR, kOmega);
%                       kR and kOmega are scalars or 3x1 [roll; pitch; yaw]
% Outputs: T (thrust), tau (body torque), e_psi (wrapped yaw error)
%
% The attitude error is split into a tilt part (independent of yaw) and a yaw
% part, so that large yaw errors never steal authority from tilt control.
e3 = [0; 0; 1];

%% Desired force (NED: F_d(3) > 0 means "push up")
F_d = drone.m * (drone.g * e3 - u_des);

% Keep a minimum vertical thrust and limit the tilt of F_d
F_d(3) = max(F_d(3), 0.3 * drone.m * drone.g);
Fh_max = F_d(3) * tan(drone.max_tilt);
if norm(F_d(1:2)) > Fh_max
    F_d(1:2) = F_d(1:2) * (Fh_max / norm(F_d(1:2)));
end

%% Thrust and desired body z-axis
b3  = R * e3;
T   = max(0, min(drone.T_max, dot(F_d, b3)));
b3d = F_d / norm(F_d);

%% Attitude errors
% Tilt error in body frame (same sign convention as Lee's e_R)
e_tilt = R' * cross(b3d, b3);

% Yaw error about the world z-axis (ZYX yaw), wrapped to [-pi, pi]
psi   = atan2(R(2,1), R(1,1));
e_psi = atan2(sin(psi - psi_d), cos(psi - psi_d));
e_yaw = R' * (e3 * e_psi);

% Angular velocity error with yaw-rate feedforward
Omega_d = R' * (e3 * dpsi_d);
e_Omega = Omega - Omega_d;

%% Torque (PD on attitude + gyroscopic compensation)
tau = -drone.kR(:) .* (e_tilt + e_yaw) - drone.kOmega(:) .* e_Omega ...
    + cross(Omega, drone.J * Omega);
end
