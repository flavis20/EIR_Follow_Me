%% INSEGUI BILL - Versione stabile (decollo + inseguimento dietro Bill)
clear; clc; close all;

addpath('C:/Program Files/CoppeliaRobotics/CoppeliaSimEdu/programming/zmqRemoteApi/clients/matlab');

client = RemoteAPIClient();
sim    = client.require('sim');
client.setStepping(true);

drone_h = sim.getObject('/Quadcopter');
bill_h  = sim.getObject('/Bill');

% --- Parametri fisici nativi di /Quadcopter ---
quad.m      = 0.52;
quad.g      = 9.81;
quad.J      = diag([0.0025, 0.0025, 0.0045]);
quad.T_max  = 2.0 * quad.m * quad.g;

% --- Guadagni ---
quad.kR     = 0.08;
quad.kOmega = 0.025;
Kp          = 2.0;
Kd          = 2.5;

sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(45.0 / dt);

% Punto iniziale del drone in NED (per i primi 3s di decollo)
p_init = cell2mat(sim.getObjectPosition(drone_h, -1))';
[p0, ~, ~, ~] = sim2ned(p_init, zeros(3,1), eye(3), zeros(3,1));

dist_behind = 1.5;   % distanza dietro Bill [m]
height_des  = 1.5;   % quota desiderata [m]
psi_d       = 0;     % yaw fisso (stabile al 100%)
e3          = [0; 0; 1];

for k = 1:N
    t = k * dt;

    % 1. Lettura stato drone -> NED
    p_sim  = cell2mat(sim.getObjectPosition(drone_h, -1))';
    [dp_sim, om_sim] = sim.getObjectVelocity(drone_h);
    M = reshape(cell2mat(sim.getObjectMatrix(drone_h, -1)), 4, 3)';
    R_sim = M(1:3, 1:3);

    [p, dp, R, Omega] = sim2ned(p_sim, cell2mat(dp_sim)', R_sim, cell2mat(om_sim)');

    % 2. Lettura posizione e direzione orizzontale di Bill nel mondo CoppeliaSim
    p_bill_sim = cell2mat(sim.getObjectPosition(bill_h, -1))';
    M_bill     = reshape(cell2mat(sim.getObjectMatrix(bill_h, -1)), 4, 3)';

    dir_xy = [M_bill(1, 1); M_bill(2, 1); 0];
    dir_xy = dir_xy / max(norm(dir_xy), 1e-6);

    % 3. Traiettoria desiderata
    if t < 3.0
        p_d = [p0(1); p0(2); -height_des];
    else
        p_behind_sim = [p_bill_sim(1:2) - dist_behind * dir_xy(1:2); height_des];
        [p_d, ~, ~, ~] = sim2ned(p_behind_sim, zeros(3,1), eye(3), zeros(3,1));
    end
    dp_d  = [0; 0; 0];
    ddp_d = [0; 0; 0];

    % 4. Controllo posizione + assetto su SO(3)
    u_star = ddp_d + Kp * (p_d - p) + Kd * (dp_d - dp);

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

    % 5. Invio spinta e coppie a CoppeliaSim
    [T_sim, tau_b_sim] = ned2sim(T, tau);
    sim.addForceAndTorque(drone_h, (R_sim * [0; 0; T_sim])', (R_sim * tau_b_sim)');
    client.step();
end

sim.stopSimulation();