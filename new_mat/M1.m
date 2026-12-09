%% MILESTONE M1 - Person Following & Static Obstacles
% Coppelia path to connect scene and code
clear; clc; close all;

% CoppeliaSim ZMQ Remote API path (automatic OS detection)
if ismac
    % Viola (macOS)
    addpath('/Applications/coppeliaSim.app/Contents/Resources/programming/zmqRemoteApi/clients/matlab');
elseif isunix
    % Moraz
    addpath('/home/moraz/Scaricati/CoppeliaSim_Edu_V4_10_0_rev0_Ubuntu24_04/programming/zmqRemoteApi/clients/matlab');
elseif ispc
    % Flavio
    addpath('C:/Program Files/CoppeliaRobotics/CoppeliaSimEdu/programming/zmqRemoteApi/clients/matlab');
end

client = RemoteAPIClient();
sim    = client.require('sim');
client.setStepping(true);

% scene objects
drone_h = sim.getObject('/Quadcopter');
bill_h  = sim.getObject('/Bill');
obs_handles = [
    sim.getObject('/Tree1');
    sim.getObject('/Tree2');
    sim.getObject('/Tree3');
    sim.getObject('/Tree4');
    sim.getObject('/Bench')
    ];
num_obs = length(obs_handles);
% drone parameters
quad.m      = 0.52;
quad.g      = 9.81;
quad.J      = diag([0.0025, 0.0025, 0.0045]);
quad.T_max  = 2.0 * quad.m * quad.g;

% Gains
quad.kR     = 0.15;
quad.kOmega = 0.1;
Kp          = 2.2;
Kd          = 3.0;

% CBF parameters
cbf_params.mu            = 0.48;
cbf_params.alpha         = 1.5;    % smooth damping near obstacle
cbf_params.r_drone       = 0.45;   
cbf_params.d_margin      = 0.35;   % safety margin
cbf_params.delta1_offset = 0.55;   % hysteresis range

sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(45.0 / dt);

% M1 metrics
t_hist          = (0:N-1) * dt;
err_follow_hist = zeros(1, N);
min_dist_hist   = zeros(1, N);
cbf_active_hist = zeros(1, N);
pos_drone_hist  = zeros(3, N);
pos_bill_hist   = zeros(3, N);

p_init = cell2mat(sim.getObjectPosition(drone_h, -1))';
[p0, ~, ~, ~] = sim2ned(p_init, zeros(3,1), eye(3), zeros(3,1));

p_bill_init = cell2mat(sim.getObjectPosition(bill_h, -1))';
[p_bill_prev, ~, ~, ~] = sim2ned(p_bill_init, zeros(3,1), eye(3), zeros(3,1));
dp_bill_filt = zeros(3, 1);

dist_behind = 1.5;   % distance behind Bill
height_des  = 1.5;   % target height [m]

psi_d = 0;
cbf_state   = false; % hysteresis' memeory
switches    = 0;

for k = 1:N
    t = k * dt;

    % position and velocity of the quadrotor + conversion in NED
    p_sim  = cell2mat(sim.getObjectPosition(drone_h, -1))';
    [dp_sim, om_sim] = sim.getObjectVelocity(drone_h);
    M = reshape(cell2mat(sim.getObjectMatrix(drone_h, -1)), 4, 3)';
    R_sim = M(1:3, 1:3);

    [p, dp, R, Omega] = sim2ned(p_sim, cell2mat(dp_sim)', R_sim, cell2mat(om_sim)');

    % position and velocity of Bill + conversion in NED
    p_bill_sim = cell2mat(sim.getObjectPosition(bill_h, -1))';
    M_bill     = reshape(cell2mat(sim.getObjectMatrix(bill_h, -1)), 4, 3)';
    [p_bill_ned, ~, ~, ~] = sim2ned(p_bill_sim, zeros(3,1), eye(3), zeros(3,1));

    dp_bill_raw  = (p_bill_ned - p_bill_prev) / dt;
    dp_bill_filt = 0.85 * dp_bill_filt + 0.15 * dp_bill_raw;
    p_bill_prev  = p_bill_ned;

    dir_xy = [M_bill(1, 1); M_bill(2, 1); 0];
    dir_xy = dir_xy / max(norm(dir_xy), 1e-6);    

        
    % Obstacles position
    P_obs_ned = zeros(3, num_obs);
    dists_2d  = zeros(1, num_obs);
    for i = 1:num_obs
        p_obs_sim = cell2mat(sim.getObjectPosition(obs_handles(i), -1))';
        [p_obs_i, ~, ~, ~] = sim2ned(p_obs_sim, zeros(3,1), eye(3), zeros(3,1));
        p_obs_i(3) = p(3);
        P_obs_ned(:, i) = p_obs_i;
        dists_2d(i)     = norm(p - p_obs_i);
    end

    % desired trajectory with feedforward
    if t < 3.0
        p_d  = [p0(1); p0(2); -height_des];
        dp_d = [0; 0; 0];
        psi_d = 0;
    else
        p_behind_sim = [p_bill_sim(1:2) - dist_behind * dir_xy(1:2); height_des];
        [p_d, ~, ~, ~] = sim2ned(p_behind_sim, zeros(3,1), eye(3), zeros(3,1));
        dp_d  = dp_bill_filt;
        vec_to_bill = p_bill_ned - p;
        psi_target = -atan2(p_bill_sim(2) - p_sim(2), p_bill_sim(1) - p_sim(1));

        % Inseguimento dolce dello yaw (max 1.5 rad/s)
        err_psi = atan2(sin(psi_target - psi_d), cos(psi_target - psi_d));
        psi_d   = psi_d + max(-1.5 * dt, min(1.5 * dt, err_psi));
    end
    ddp_d = [0; 0; 0];

    % nominal controller + cbf hysteresis
    u_star = nominal_controller(Kp, Kd, p, dp, p_d, dp_d, ddp_d);

    [d_closest, idx_closest] = min(dists_2d);
    p_obs_closest = P_obs_ned(:, idx_closest);

    [u_safe, is_active] = cbf_static_analytical(p, dp, u_star, p_obs_closest, cbf_params, cbf_state);
    if is_active ~= cbf_state
        switches = switches + 1;
    end
    cbf_state = is_active;

    % SE(3) controller
    [T_ned, tau_ned]   = SE3_attitude_controller(R, Omega, u_safe, psi_d, quad);
    [T_sim, tau_b_sim] = ned2sim(T_ned, tau_ned);

    sim.addForceAndTorque(drone_h, (R_sim * [0; 0; T_sim])', (R_sim * tau_b_sim)');
    client.step();

    % saving metrics
    err_follow_hist(k)  = norm(p - p_d);
    min_dist_hist(k)    = d_closest - cbf_params.r_drone;
    cbf_active_hist(k)  = is_active;
    pos_drone_hist(:,k) = p;
    pos_bill_hist(:,k)  = p_bill_ned;
end

sim.stopSimulation();

%% 8. Report and plots
idx_post = round(3.0 / dt):N;
fprintf('\n=== MILESTONE M1 metrics ===\n');
fprintf('Trajectory error RMS:   %.3f m\n', rms(err_follow_hist(idx_post)));
fprintf('Trajectory error Max:   %.3f m\n', max(err_follow_hist(idx_post)));
fprintf('Minimum obstacle distance:  %.3f m (0 collisions = > 0)\n', min(min_dist_hist));
fprintf('Active time CBF:          %.1f %%\n', 100 * mean(cbf_active_hist));
fprintf('CBF Commutaion (switch): %d (%.2f switches/s)\n', switches, switches / (N * dt));

figure('Name', 'Milestone M1', 'Color', 'w');

subplot(2,2,1);
plot(t_hist, err_follow_hist, 'b-', 'LineWidth', 1.5); grid on;
xline(3.0, 'k--'); ylabel('Error [m]'); title('Trajectory error ||p - p_d||');

subplot(2,2,2);
plot(t_hist, min_dist_hist, 'r-', 'LineWidth', 1.5); hold on;
yline(0, 'k--', 'Collision'); grid on;
ylabel('Distance [m]'); title('Minimum distance from obstacles');

subplot(2,2,[3 4]);
plot(pos_bill_hist(2,:), pos_bill_hist(1,:), 'g--', 'LineWidth', 1.5); hold on;
plot(pos_drone_hist(2,:), pos_drone_hist(1,:), 'b-', 'LineWidth', 1.5);
plot(P_obs_ned(2,:), P_obs_ned(1,:), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
axis equal; grid on; xlabel('Est [m]'); ylabel('Nord [m]');
legend('Bill trajectory', 'Drone trajectory', '/Tree1','/Tree2','/Tree3','/Tree4','Bench');
title('2D Fly map');


