function [T, tau, e_psi] = SE3_attitude_controller(R, Omega, u_des, psi_d, dpsi_d, drone)
% Geometric attitude controller (NED, body FRD) - tilt-prioritized version.
%  - thrust and desired b3d as in Lee et al. (CDC 2010)
%  - desired tilt limited to drone.max_tilt (physical protection)
%  - attitude error split into TILT (independent of yaw) + YAW
%  - yaw-rate feedforward Omega_d
% drone.kR, drone.kOmega: scalars or 3x1 vectors [roll; pitch; yaw].
e3 = [0; 0; 1];

% desired force (NED: F_d(3) > 0 means "push up")
F_d = drone.m * (drone.g * e3 - u_des);

% keep a minimum vertical thrust and limit the tilt of F_d
F_d(3) = max(F_d(3), 0.3 * drone.m * drone.g);
Fh_max = F_d(3) * tan(drone.max_tilt);
if norm(F_d(1:2)) > Fh_max
    F_d(1:2) = F_d(1:2) * (Fh_max / norm(F_d(1:2)));
end

b3 = R * e3;
T  = max(0, min(drone.T_max, dot(F_d, b3)));
b3d = F_d / norm(F_d);

% tilt error (body frame), same sign convention as Lee's e_R
e_tilt = R' * cross(b3d, b3);

% yaw error about world z (ZYX yaw), wrapped to [-pi, pi]
psi   = atan2(R(2,1), R(1,1));
e_psi = atan2(sin(psi - psi_d), cos(psi - psi_d));
e_yaw = R' * (e3 * e_psi);

% angular velocity error with yaw-rate feedforward
Omega_d = R' * (e3 * dpsi_d);
e_Omega = Omega - Omega_d;

tau = -drone.kR(:) .* (e_tilt + e_yaw) - drone.kOmega(:) .* e_Omega ...
    + cross(Omega, drone.J * Omega);
end
