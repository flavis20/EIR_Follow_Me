function [T, tau] = so3_attitude_controller(R, Omega, u_des, psi_d, quad)
% Controllo geometrico su SO(3) (anello interno)
e3 = [0; 0; 1];

% Forza desiderata in NED e spinta scalare proiettata sull'asse z_body
F_d = quad.m * (quad.g * e3 - u_des);
T   = max(0, min(quad.T_max, dot(F_d, R * e3)));

% Matrice di rotazione desiderata R_d = [b1d, b2d, b3d]
if norm(F_d) > 1e-6
    b3d = F_d / norm(F_d);
else
    b3d = e3;
end

b1c = [cos(psi_d); sin(psi_d); 0];
b2d = cross(b3d, b1c);
b2d = b2d / norm(b2d);
b1d = cross(b2d, b3d);
R_d = [b1d, b2d, b3d];

% Errore di assetto su SO(3) e coppia di controllo
E_R = 0.5 * (R_d' * R - R' * R_d);
e_R = [E_R(3, 2); E_R(1, 3); E_R(2, 1)];

tau = -quad.kR .* e_R - quad.kOmega .* Omega + cross(Omega, quad.J * Omega);
end