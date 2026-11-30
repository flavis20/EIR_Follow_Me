%% TEST CERCHIO (ANELLO) - Quadcopter nativo CoppeliaSim
clear; clc; close all;

addpath('C:/Program Files/CoppeliaRobotics/CoppeliaSimEdu/programming/zmqRemoteApi/clients/matlab');

client = RemoteAPIClient();
sim    = client.require('sim');
client.setStepping(true);

drone_h = sim.getObject('/Quadcopter');

% Parametri fisici nativi di /Quadcopter (0.12 kg corpo + 4*0.10 kg rotori)
quad.m      = 0.52;
quad.g      = 9.81;
quad.J      = diag([0.0025, 0.0025, 0.0045]);
quad.T_max  = 2.0 * quad.m * quad.g;

% Guadagni calibrati sull'inerzia nativa
quad.kR     = 0.08;
quad.kOmega = 0.025;
Kp          = 2.0;
Kd          = 2.5;

sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(25.0 / dt);   % 25 secondi simulati

% Posizione iniziale -> centro del cerchio a quota 1.5 m
p_init = cell2mat(sim.getObjectPosition(drone_h, -1))';
[p0_ned, ~, ~, ~] = sim2ned(p_init, zeros(3,1), eye(3), zeros(3,1));

center  = [p0_ned(1); p0_ned(2); -1.5];   % centro del cerchio [m] in NED
R_traj  = 1.5;                            % raggio del cerchio [m]
omega_t = 2 * pi / 12;                    % velocità angolare: 1 giro in 12 s
psi_d   = 0;                              % yaw fisso a 0 (nessuna rotazione su se stesso)

e3 = [0; 0; 1];

for k = 1:N
    t = k * dt;

    % 1. Lettura stato da CoppeliaSim -> NED
    p_sim  = cell2mat(sim.getObjectPosition(drone_h, -1))';
    [dp_sim, om_sim] = sim.getObjectVelocity(drone_h);
    M = reshape(cell2mat(sim.getObjectMatrix(drone_h, -1)), 4, 3)';
    R_sim = M(1:3, 1:3);

    [p, dp, R, Omega] = sim2ned(p_sim, cell2mat(dp_sim)', R_sim, cell2mat(om_sim)');

    % 2. Traiettoria: primi 3s raggiunge il bordo del cerchio a 1.5m, poi gira
    if t < 3.0
        p_d   = [center(1) + R_traj; center(2); center(3)];
        dp_d  = [0; 0; 0];
        ddp_d = [0; 0; 0];
    else
        ang   = omega_t * (t - 3.0);
        p_d   = center + R_traj * [cos(ang); sin(ang); 0];
        dp_d  = R_traj * omega_t * [-sin(ang); cos(ang); 0];
        ddp_d = R_traj * omega_t^2 * [-cos(ang); -sin(ang); 0];
    end

    % 3. Controllo posizione (anello esterno + feedforward)
    u_star = ddp_d + Kp * (p_d - p) + Kd * (dp_d - dp);

    % 4. Controllo assetto su SO(3) (anello interno)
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