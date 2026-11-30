%% INSEGUI BILL CON OSTACOLO STATICO E CBF (Milestone M1)
clear; clc; close all;

addpath('C:/Program Files/CoppeliaRobotics/CoppeliaSimEdu/programming/zmqRemoteApi/clients/matlab');

client = RemoteAPIClient();
sim    = client.require('sim');
client.setStepping(true);

drone_h = sim.getObject('/Quadcopter');
bill_h  = sim.getObject('/Bill');

% Ostacoli statici nella scena (aggiungi o togli handle in base alla tua scena)
obs_handles = [
    sim.getObject('/Tree1')
];
num_obs = length(obs_handles);

% --- Parametri fisici nativi di /Quadcopter ---
quad.m      = 0.52;
quad.g      = 9.81;
quad.J      = diag([0.0025, 0.0025, 0.0045]);
quad.T_max  = 2.0 * quad.m * quad.g;

% --- Guadagni (identici alla versione stabile che segue Bill) ---
quad.kR     = 0.08;
quad.kOmega = 0.025;
Kp          = 2.0;
Kd          = 3.0;

% --- Parametri CBF (Teorema 1 richiede mu < min(2/Kd, 2*Kd/(Kp + Kd^2)) = 0.61) ---
cbf_params.mu            = 0.50;   % era 0.40 (più alto = frenata più dolce, meno rimbalzi; resta < 0.54)
cbf_params.r_drone       = 0.45;
cbf_params.d_margin      = 0.40;   % era 0.30 -> raggio sicuro d_min = 0.85 m
cbf_params.delta1_offset = 0.65;   % era 0.20 -> si accorge dell'ostacolo a ~1.17 m invece che 0.87 m

sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(45.0 / dt);

t_hist          = (0:N-1) * dt;
err_follow_hist = zeros(1, N);
min_dist_hist   = zeros(1, N);
cbf_active_hist = zeros(1, N);

% Punto iniziale del drone in NED (per i primi 3s di decollo)
p_init = cell2mat(sim.getObjectPosition(drone_h, -1))';
[p0, ~, ~, ~] = sim2ned(p_init, zeros(3,1), eye(3), zeros(3,1));

dist_behind = 1.5;   % distanza dietro Bill [m]
height_des  = 1.5;   % quota desiderata [m]
psi_d       = 0;     % yaw fisso stabile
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

    % 3. Lettura ostacoli statici -> NED (proiettati alla quota del drone)
    P_obs_ned = zeros(3, num_obs);
    dists_2d  = zeros(1, num_obs);
    for i = 1:num_obs
        p_obs_sim = cell2mat(sim.getObjectPosition(obs_handles(i), -1))';
        [p_obs_i, ~, ~, ~] = sim2ned(p_obs_sim, zeros(3,1), eye(3), zeros(3,1));
        p_obs_i(3) = p(3);   % tratta l'ostacolo come cilindro verticale alla quota del drone
        P_obs_ned(:, i) = p_obs_i;
        dists_2d(i)     = norm(p - p_obs_i);
    end

    % 4. Traiettoria desiderata
    if t < 3.0
        p_d = [p0(1); p0(2); -height_des];
    else
        p_behind_sim = [p_bill_sim(1:2) - dist_behind * dir_xy(1:2); height_des];
        [p_d, ~, ~, ~] = sim2ned(p_behind_sim, zeros(3,1), eye(3), zeros(3,1));
    end
    dp_d  = [0; 0; 0];
    ddp_d = [0; 0; 0];

    % 5. Controllo nominale + filtro di sicurezza CBF sull'ostacolo più vicino
    u_star = ddp_d + Kp * (p_d - p) + Kd * (dp_d - dp);

    [d_closest, idx_closest] = min(dists_2d);
    p_obs_closest = P_obs_ned(:, idx_closest);

    [u_safe, is_active] = cbf(p, dp, u_star, p_obs_closest, cbf_params);

    % 6. Controllo assetto su SO(3) e invio spinta/coppie a CoppeliaSim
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

    [T_sim, tau_b_sim] = ned2sim(T, tau);
    sim.addForceAndTorque(drone_h, (R_sim * [0; 0; T_sim])', (R_sim * tau_b_sim)');
    client.step();

    % 7. Salvataggio metriche
    err_follow_hist(k) = norm(p - p_d);
    min_dist_hist(k)   = d_closest - cbf_params.r_drone;
    cbf_active_hist(k) = is_active;
end

sim.stopSimulation();

fprintf('CBF attiva per il %.1f%% del tempo | Distanza minima: %.3f m\n', ...
    100 * mean(cbf_active_hist), min(min_dist_hist));

figure('Name', 'Milestone M1 - Risultati', 'Color', 'w');
subplot(2,1,1);
plot(t_hist, err_follow_hist, 'b-', 'LineWidth', 1.5); grid on;
ylabel('Errore [m]'); title('Errore di inseguimento ||p - p_d||');

subplot(2,1,2);
plot(t_hist, min_dist_hist, 'r-', 'LineWidth', 1.5); hold on;
yline(0, 'k--', 'Collisione'); grid on;
xlabel('Tempo [s]'); ylabel('Distanza min [m]'); title('Distanza minima dagli ostacoli');