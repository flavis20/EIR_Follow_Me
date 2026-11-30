%% MILESTONE M1 COMPLETA - Person Following & Static Obstacles (Project P7)
clear; clc; close all;

addpath('C:/Program Files/CoppeliaRobotics/CoppeliaSimEdu/programming/zmqRemoteApi/clients/matlab');

client = RemoteAPIClient();
sim    = client.require('sim');
client.setStepping(true);

drone_h = sim.getObject('/Quadcopter');
bill_h  = sim.getObject('/Bill');

% Ostacoli statici nella scena (commenta quelli che non hai ancora inserito)
obs_handles = [
    sim.getObject('/Tree1');
    sim.getObject('/Tree2');
    sim.getObject('/Bench')
];
num_obs = length(obs_handles);

% --- Parametri fisici nativi di /Quadcopter ---
quad.m      = 0.52;
quad.g      = 9.81;
quad.J      = diag([0.0025, 0.0025, 0.0045]);
quad.T_max  = 2.0 * quad.m * quad.g;

% --- Guadagni calibrati ---
quad.kR     = 0.08;
quad.kOmega = 0.025;
Kp          = 2.2;
Kd          = 3.0;

% --- Parametri CBF migliorati (mu < 0.54 per Teorema 1) ---
cbf_params.mu            = 0.48;
cbf_params.alpha         = 1.5;    % smorzamento dolce vicino al bordo sicuro
cbf_params.r_drone       = 0.45;   % raggio sfera di ingombro drone [m]
cbf_params.d_margin      = 0.35;   % margine di sicurezza [m]
cbf_params.delta1_offset = 0.55;   % fascia di isteresi [m^2]

sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(45.0 / dt);

% Log delle metriche M1
t_hist          = (0:N-1) * dt;
err_follow_hist = zeros(1, N);
min_dist_hist   = zeros(1, N);
cbf_active_hist = zeros(1, N);
pos_drone_hist  = zeros(3, N);
pos_bill_hist   = zeros(3, N);

p_init = cell2mat(sim.getObjectPosition(drone_h, -1))';
[p0, ~, ~, ~] = sim2ned_local(p_init, zeros(3,1), eye(3), zeros(3,1));

p_bill_init = cell2mat(sim.getObjectPosition(bill_h, -1))';
[p_bill_prev, ~, ~, ~] = sim2ned_local(p_bill_init, zeros(3,1), eye(3), zeros(3,1));
dp_bill_filt = zeros(3, 1);

dist_behind = 1.5;   % distanza dietro Bill [m]
height_des  = 1.5;   % quota desiderata [m]
psi_d       = 0;     % yaw fisso stabile
cbf_state   = false; % memoria per l'isteresi
switches    = 0;

for k = 1:N
    t = k * dt;

    % 1. Lettura stato drone -> NED
    p_sim  = cell2mat(sim.getObjectPosition(drone_h, -1))';
    [dp_sim, om_sim] = sim.getObjectVelocity(drone_h);
    M = reshape(cell2mat(sim.getObjectMatrix(drone_h, -1)), 4, 3)';
    R_sim = M(1:3, 1:3);

    [p, dp, R, Omega] = sim2ned_local(p_sim, cell2mat(dp_sim)', R_sim, cell2mat(om_sim)');

    % 2. Lettura posizione, direzione e velocità filtrata di Bill
    p_bill_sim = cell2mat(sim.getObjectPosition(bill_h, -1))';
    M_bill     = reshape(cell2mat(sim.getObjectMatrix(bill_h, -1)), 4, 3)';
    [p_bill_ned, ~, ~, ~] = sim2ned_local(p_bill_sim, zeros(3,1), eye(3), zeros(3,1));

    dp_bill_raw  = (p_bill_ned - p_bill_prev) / dt;
    dp_bill_filt = 0.85 * dp_bill_filt + 0.15 * dp_bill_raw;
    p_bill_prev  = p_bill_ned;

    dir_xy = [M_bill(1, 1); M_bill(2, 1); 0];
    dir_xy = dir_xy / max(norm(dir_xy), 1e-6);

    % 3. Lettura ostacoli statici -> NED (proiettati alla quota del drone)
    P_obs_ned = zeros(3, num_obs);
    dists_2d  = zeros(1, num_obs);
    for i = 1:num_obs
        p_obs_sim = cell2mat(sim.getObjectPosition(obs_handles(i), -1))';
        [p_obs_i, ~, ~, ~] = sim2ned_local(p_obs_sim, zeros(3,1), eye(3), zeros(3,1));
        p_obs_i(3) = p(3);
        P_obs_ned(:, i) = p_obs_i;
        dists_2d(i)     = norm(p - p_obs_i);
    end

    % 4. Traiettoria desiderata con feedforward di velocità
    if t < 3.0
        p_d  = [p0(1); p0(2); -height_des];
        dp_d = [0; 0; 0];
    else
        p_behind_sim = [p_bill_sim(1:2) - dist_behind * dir_xy(1:2); height_des];
        [p_d, ~, ~, ~] = sim2ned_local(p_behind_sim, zeros(3,1), eye(3), zeros(3,1));
        dp_d = dp_bill_filt;
    end
    ddp_d = [0; 0; 0];

    % 5. Controllo nominale + CBF con isteresi sull'ostacolo più vicino
    u_star = nominal_controller_local(Kp, Kd, p, dp, p_d, dp_d, ddp_d);

    [d_closest, idx_closest] = min(dists_2d);
    p_obs_closest = P_obs_ned(:, idx_closest);

    [u_safe, is_active] = cbf_static_analytical(p, dp, u_star, p_obs_closest, cbf_params, cbf_state);
    if is_active ~= cbf_state
        switches = switches + 1;
    end
    cbf_state = is_active;

    % 6. Controllo assetto su SO(3) e invio a CoppeliaSim
    [T_ned, tau_ned]   = so3_attitude_controller_local(R, Omega, u_safe, psi_d, quad);
    [T_sim, tau_b_sim] = ned2sim_local(T_ned, tau_ned);

    sim.addForceAndTorque(drone_h, (R_sim * [0; 0; T_sim])', (R_sim * tau_b_sim)');
    client.step();

    % 7. Salvataggio metriche
    err_follow_hist(k)  = norm(p - p_d);
    min_dist_hist(k)    = d_closest - cbf_params.r_drone;
    cbf_active_hist(k)  = is_active;
    pos_drone_hist(:,k) = p;
    pos_bill_hist(:,k)  = p_bill_ned;
end

sim.stopSimulation();

%% 8. Report numerico e grafici M1
idx_post = round(3.0 / dt):N;
fprintf('\n=== METRICHE MILESTONE M1 ===\n');
fprintf('Errore inseguimento RMS:   %.3f m\n', rms(err_follow_hist(idx_post)));
fprintf('Errore inseguimento Max:   %.3f m\n', max(err_follow_hist(idx_post)));
fprintf('Distanza minima ostacoli:  %.3f m (0 collisioni = > 0)\n', min(min_dist_hist));
fprintf('Tempo attivo CBF:          %.1f %%\n', 100 * mean(cbf_active_hist));
fprintf('Commutazioni CBF (switch): %d (%.2f switches/s)\n', switches, switches / (N * dt));

figure('Name', 'Milestone M1 - Analisi Completa', 'Color', 'w');

subplot(2,2,1);
plot(t_hist, err_follow_hist, 'b-', 'LineWidth', 1.5); grid on;
xline(3.0, 'k--'); ylabel('Errore [m]'); title('Errore di inseguimento ||p - p_d||');

subplot(2,2,2);
plot(t_hist, min_dist_hist, 'r-', 'LineWidth', 1.5); hold on;
yline(0, 'k--', 'Collisione'); grid on;
ylabel('Distanza [m]'); title('Distanza minima dagli ostacoli');

subplot(2,2,[3 4]);
plot(pos_bill_hist(2,:), pos_bill_hist(1,:), 'g--', 'LineWidth', 1.5); hold on;
plot(pos_drone_hist(2,:), pos_drone_hist(1,:), 'b-', 'LineWidth', 1.5);
plot(P_obs_ned(2,:), P_obs_ned(1,:), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
axis equal; grid on; xlabel('Est [m]'); ylabel('Nord [m]');
legend('Traiettoria Bill', 'Traiettoria Drone', 'Ostacoli');
title('Mappa 2D del volo e aggiramento ostacoli');

%% --- FUNZIONI LOCALI ---
function [p_ned, dp_ned, R_ned, Omega_ned] = sim2ned_local(p_sim, dp_sim, R_sim, Omega_sim)
P = [0  1  0;
     1  0  0;
     0  0 -1];
p_ned     = P * p_sim;
dp_ned    = P * dp_sim;
R_ned     = P * R_sim * P';
Omega_ned = P * (R_sim' * Omega_sim);
end

function [T_sim, tau_sim] = ned2sim_local(T_ned, tau_ned)
P = [0  1  0;
     1  0  0;
     0  0 -1];
T_sim   = T_ned;
tau_sim = P' * tau_ned;
end

function u_star = nominal_controller_local(Kp, Kd, p, dp, p_d, dp_d, ddp_d)
u_star = ddp_d + Kp * (p_d - p) + Kd * (dp_d - dp);
end

function [T, tau] = so3_attitude_controller_local(R, Omega, u_safe, psi_d, quad)
e3  = [0; 0; 1];
F_d = quad.m * (quad.g * e3 - u_safe);
T   = max(0, min(quad.T_max, dot(F_d, R * e3)));

b3d = F_d / max(norm(F_d), 1e-6);
b1c = [cos(psi_d); sin(psi_d); 0];
b2d = cross(b3d, b1c); b2d = b2d / norm(b2d);
b1d = cross(b2d, b3d);
R_d = [b1d, b2d, b3d];

E_R = 0.5 * (R_d' * R - R' * R_d);
e_R = [E_R(3,2); E_R(1,3); E_R(2,1)];
tau = -quad.kR * e_R - quad.kOmega * Omega + cross(Omega, quad.J * Omega);
end