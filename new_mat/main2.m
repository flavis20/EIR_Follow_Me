clear; clc; close all;
addpath('C:/Program Files/CoppeliaRobotics/CoppeliaSimEdu/programming/zmqRemoteApi/clients/matlab');

client = RemoteAPIClient();
sim    = client.require('sim');
client.setStepping(true);

drone_h = sim.getObject('/Quadcopter');

% Parametri nativi del Quadcopter di CoppeliaSim (0.12 kg corpo + 4*0.10 kg rotori)
quad.m      = 0.52;
quad.g      = 9.81;
quad.J      = diag([0.0025, 0.0025, 0.0045]);
quad.T_max  = 2.0 * quad.m * quad.g;

% Guadagni calibrati su questa inerzia piccola
quad.kR     = 0.08;
quad.kOmega = 0.025;
Kp          = 2.0;
Kd          = 2.5;

sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(10.0 / dt);   % 10 secondi di test hovering

p_init = cell2mat(sim.getObjectPosition(drone_h, -1))';
[p0_ned, ~, ~, ~] = sim2ned(p_init, zeros(3,1), eye(3), zeros(3,1));
p_d   = [p0_ned(1); p0_ned(2); -1.5];   % resta sulla verticale e sali a 1.5 m
psi_d = 0;

e3 = [0; 0; 1];

for k = 1:N
    p_sim  = cell2mat(sim.getObjectPosition(drone_h, -1))';
    [dp_sim, om_sim] = sim.getObjectVelocity(drone_h);
    M = reshape(cell2mat(sim.getObjectMatrix(drone_h, -1)), 4, 3)';
    R_sim = M(1:3, 1:3);

    [p, dp, R, Omega] = sim2ned(p_sim, cell2mat(dp_sim)', R_sim, cell2mat(om_sim)');

    % Controllo posizione (anello esterno)
    u_star = Kp * (p_d - p) + Kd * (-dp);

    % Controllo assetto su SO(3) (anello interno)
    F_d = quad.m * (quad.g * e3 - u_star);
    T   = max(0, min(quad.T_max, dot(F_d, R * e3)));

    b3d = F_d / max(norm(F_d), 1e-6);
    b1c = [cos(psi_d); sin(psi_d); 0];
    b2d = cross(b3d, b1c); b2d = b2d / norm(b2d);
    b1d = cross(b2d, b3d);
    R_d = [b1d, b2d, b3d];

    E_R = 0.5 * (R_d' * R - R' * R_d);
    e_R = [E_R(3,2); E_R(1,3); E_R(2,1)];
    tau = -quad.kR * e_R - quad.kOmega * Omega + cross(Omega, quad.J * Omega);

    [T_sim, tau_b_sim] = ned2sim(T, tau);
    sim.addForceAndTorque(drone_h, (R_sim * [0; 0; T_sim])', (R_sim * tau_b_sim)');
    client.step();
end

sim.stopSimulation();