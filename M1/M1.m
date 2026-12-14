%% MILESTONE M1 - Person following & static obstacles
% A quadrotor in CoppeliaSim follows a walking person (Bill) along his wake while
% a CBF safety filter keeps it away from static obstacles.
% Bill's state is read directly from the simulator (no estimation in M1), and the
% obstacles are static and treated as points (radius 0).
clear; clc; close all;
addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'common'));

%% CoppeliaSim ZMQ Remote API path (OS-dependent)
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

%% Scene objects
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

%% Drone parameters
quad.m        = 0.52;
quad.g        = 9.81;
quad.J        = diag([0.0025, 0.0025, 0.0045]);
quad.T_max    = 2.0 * quad.m * quad.g;
quad.max_tilt = deg2rad(30);           % physical tilt cap [rad]

% Attitude gains [roll; pitch; yaw] (stable at dt = 50 ms)
quad.kR     = [0.15; 0.15; 0.25];
quad.kOmega = [0.08; 0.08; 0.10];

% Outer-loop PD gains and nominal acceleration saturation
Kp       = 2.2;
Kd       = 3.0;
a_xy_max = 3.0;    % [m/s^2] horizontal saturation of u_star
a_z_max  = 3.0;    % [m/s^2] vertical saturation of u_star

%% CBF parameters
% Static obstacles are handled by the same dynamic CBF used in M2/M3, with zero
% obstacle velocity and acceleration and zero obstacle radius (point-like).
cbf_params.mu            = 0.48;   % anticipation (velocity weight in the barrier)
cbf_params.alpha         = 1.5;    % class-K gain: smooth damping near the obstacle
cbf_params.r_drone       = 0.45;   % [m]
cbf_params.d_margin      = 0.35;   % [m] safety margin
cbf_params.delta1_offset = 0.55;   % hysteresis range
cbf_params.viol_hyst     = 0.25;   % deadband of the hysteresis
r_obs_point              = 0;      % obstacle radius [m] (point-like in M1)

%% Following & smooth cornering parameters
dist_behind  = 1.7;    % arc-length distance behind Bill along his wake [m]
height_des   = 1.5;    % target flight height [m]
t_takeoff    = 3.0;    % vertical take-off duration [s]
t_blend      = 3.5;    % C^2 horizontal blend onto Bill's wake [s]
wn_ref       = 2.4;    % natural frequency of the 2nd-order reference filter [rad/s]
v_ref_max    = 1.5;    % max reference speed [m/s]
a_ref_max    = 2.2;    % max reference acceleration [m/s^2]

% 7-point triangular kernel along [s_d - 1.2, s_d + 1.2] m of Bill's wake:
% the already-walked wake ahead of s_d lets the reference anticipate and round turns
wake_offsets = linspace(-1.2, 1.2, 7);
wake_weights = [1, 2, 3, 4, 3, 2, 1];
wake_weights = wake_weights / sum(wake_weights);

cam_offset   = -pi/2;  % body +X (camera front) must point at Bill
yaw_rate_max = 1.5;    % max yaw reference rate [rad/s]
k_psi_ref    = 2.0;    % yaw reference tracking gain [1/s]

%% Start simulation
sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(45.0 / dt);

%% Metrics
t_hist           = (0:N-1) * dt;
err_follow_hist  = zeros(1, N);
min_dist_hist    = zeros(1, N);
dist_bill_hist   = zeros(1, N);
cbf_active_hist  = zeros(1, N);
pos_drone_hist   = zeros(3, N);
pos_bill_hist    = zeros(3, N);
e_psi_hist       = zeros(1, N);
psi_err_los_hist = zeros(1, N);

%% Initial conditions
% Static obstacles (read once, XY only)
P_obs_xy = zeros(2, num_obs);
for i = 1:num_obs
    p_obs_i        = get_position_ned(sim, obs_handles(i));
    P_obs_xy(:, i) = p_obs_i(1:2);
end

p0          = get_position_ned(sim, drone_h);
p_bill_prev = get_position_ned(sim, bill_h);
dp_bill_filt = zeros(3, 1);

% Bill's trail, parameterized by curvilinear abscissa s
trail_p = zeros(2, N + 1);
trail_s = zeros(1, N + 1);
trail_p(:, 1) = p_bill_prev(1:2);
n_tr = 1;

% 2nd-order C^2 reference filter state (generates smooth p_d, dp_d, ddp_d)
p_d         = p0;
dp_d        = zeros(3, 1);
ddp_d       = zeros(3, 1);
target_prev = p0;
v_target_f  = zeros(3, 1);

psi_d     = NaN;
dpsi_d    = 0;
cbf_state = false;   % CBF hysteresis memory
switches  = 0;

%% Main loop
for k = 1:N
    t = k * dt;

    %% 1. Quadrotor state, converted to NED
    p_sim = cell2mat(sim.getObjectPosition(drone_h, -1))';
    [dp_sim, om_sim] = sim.getVelocity(drone_h);
    M     = reshape(cell2mat(sim.getObjectMatrix(drone_h, -1)), 4, 3)';
    R_sim = M(1:3, 1:3);

    [p, dp, R, Omega] = sim2ned(p_sim, cell2mat(dp_sim)', R_sim, cell2mat(om_sim)');

    psi_meas = atan2(R(2,1), R(1,1));
    if isnan(psi_d)
        psi_d = psi_meas;
    end

    %% 2. Bill state and trail update
    p_bill_ned = get_position_ned(sim, bill_h);

    dp_bill_raw  = (p_bill_ned - p_bill_prev) / dt;
    dp_bill_filt = 0.85 * dp_bill_filt + 0.15 * dp_bill_raw;   % low-pass filtered velocity
    p_bill_prev  = p_bill_ned;

    % Append a trail point every 2 cm of walked distance
    d_new = norm(p_bill_ned(1:2) - trail_p(:, n_tr));
    if d_new > 0.02
        n_tr = n_tr + 1;
        trail_p(:, n_tr) = p_bill_ned(1:2);
        trail_s(n_tr)    = trail_s(n_tr - 1) + d_new;
    end

    %% 3. Obstacles at the current drone altitude
    P_obs_ned = [P_obs_xy; p(3) * ones(1, num_obs)];
    dists_2d  = vecnorm(P_obs_xy - p(1:2), 2, 1);

    %% 4. Reference generation
    % 4a. Smooth wake target, blended in from the initial position (quintic, no jump)
    wake_xy   = wake_target_xy(trail_p, trail_s, n_tr, dist_behind, wake_offsets, wake_weights);
    sig_xy    = quintic_blend((t - 0.5) / t_blend);
    target_xy = (1 - sig_xy) * p0(1:2) + sig_xy * wake_xy;

    % 4b. Altitude: smooth take-off to the desired height
    sig_z  = quintic_blend(t / t_takeoff);
    z_des  = (1 - sig_z) * p0(3) + sig_z * (-height_des);
    target = [target_xy; z_des];

    % 4c. 2nd-order filter -> smooth p_d, dp_d and feedforward ddp_d
    if k == 1
        target_prev = target;
    end
    v_target_raw = (target - target_prev) / dt;
    target_prev  = target;
    v_target_f   = 0.75 * v_target_f + 0.25 * v_target_raw;

    a_ref = wn_ref^2 * (target - p_d) + 2 * wn_ref * (v_target_f - dp_d);
    a_ref(1:2) = saturate_norm(a_ref(1:2), a_ref_max);
    a_ref(3)   = max(-2.0, min(2.0, a_ref(3)));

    dp_d = dp_d + a_ref * dt;
    dp_d(1:2) = saturate_norm(dp_d(1:2), v_ref_max);
    p_d   = p_d + dp_d * dt;
    ddp_d = a_ref;   % centripetal + tangential acceleration feedforward

    %% 5. Yaw reference: line of sight (LOS) to Bill + analytic rate feedforward
    r_los    = p_bill_ned(1:2) - p(1:2);
    v_rel    = dp_bill_filt(1:2) - dp(1:2);
    r2       = max(r_los' * r_los, 1.0);
    psi_los  = atan2(r_los(2), r_los(1)) + cam_offset;
    dpsi_los = (r_los(1) * v_rel(2) - r_los(2) * v_rel(1)) / r2;   % LOS angular rate
    err_los  = wrap_angle(psi_los - psi_d);
    if t >= 1.5
        dpsi_d = dpsi_los + k_psi_ref * err_los;
        dpsi_d = max(-yaw_rate_max, min(yaw_rate_max, dpsi_d));
        psi_d  = psi_d + dpsi_d * dt;
    else
        dpsi_d = 0;
    end
    psi_err_los_hist(k) = wrap_angle(psi_los - psi_meas);

    %% 6. Nominal PD controller + CBF safety filter
    u_star = nominal_controller(Kp, Kd, p, dp, p_d, dp_d, ddp_d);
    u_star(1:2) = saturate_norm(u_star(1:2), a_xy_max);
    u_star(3)   = max(-a_z_max, min(a_z_max, u_star(3)));

    % The filter handles the closest obstacle only
    [d_closest, idx_closest] = min(dists_2d);
    p_obs_closest = P_obs_ned(:, idx_closest);

    [u_safe, is_active] = cbf_dynamic_analytical(p, dp, u_star, p_obs_closest, ...
        zeros(3, 1), zeros(3, 1), cbf_params, cbf_state, r_obs_point);
    if is_active ~= cbf_state
        switches = switches + 1;
    end
    cbf_state = is_active;

    %% 7. SE(3) attitude controller + actuation in CoppeliaSim
    [T_ned, tau_ned, e_psi] = SE3_attitude_controller(R, Omega, u_safe, psi_d, dpsi_d, quad);
    [T_sim, tau_b_sim]      = ned2sim(T_ned, tau_ned);

    sim.addForceAndTorque(drone_h, (R_sim * [0; 0; T_sim])', (R_sim * tau_b_sim)');
    client.step();

    %% 8. Save metrics
    err_follow_hist(k)  = norm(p - p_d);
    min_dist_hist(k)    = d_closest - cbf_params.r_drone;
    dist_bill_hist(k)   = norm(p(1:2) - p_bill_ned(1:2));
    cbf_active_hist(k)  = is_active;
    pos_drone_hist(:,k) = p;
    pos_bill_hist(:,k)  = p_bill_ned;
    e_psi_hist(k)       = e_psi;

    % Safety stop if the drone crashes
    if -p(3) < 0.15 && t > t_takeoff
        fprintf('Drone below 0.15 m at t = %.2f s -> stop\n', t);
        N = k; break;
    end
end

sim.stopSimulation();

%% Report
t_hist   = t_hist(1:N);
idx_post = max(1, round(t_takeoff / dt)):N;   % samples after take-off
fprintf('\n=== MILESTONE M1 metrics ===\n');
fprintf('Trajectory error RMS:                %.3f m\n', rms(err_follow_hist(idx_post)));
fprintf('Trajectory error Max:                %.3f m\n', max(err_follow_hist(idx_post)));
fprintf('Minimum obstacle distance:           %.3f m (0 collisions => > 0)\n', min(min_dist_hist(1:N)));
fprintf('Minimum distance from Bill:          %.3f m\n', min(dist_bill_hist(idx_post)));
fprintf('Active time CBF:                     %.1f %%\n', 100 * mean(cbf_active_hist(1:N)));
fprintf('CBF switches:                        %d (%.2f switches/s)\n', switches, switches / (N * dt));
fprintf('Yaw tracking error max (psi-psi_d):  %.1f deg\n', rad2deg(max(abs(e_psi_hist(idx_post)))));
fprintf('Pointing error to Bill RMS / max:    %.1f / %.1f deg\n', ...
    rad2deg(rms(psi_err_los_hist(idx_post))), rad2deg(max(abs(psi_err_los_hist(idx_post)))));

%% Plots
figure('Name', 'Yaw / pointing', 'Color', 'w');
plot(t_hist, rad2deg(psi_err_los_hist(1:N)), 'm-', 'LineWidth', 1.5); hold on;
plot(t_hist, rad2deg(e_psi_hist(1:N)), 'k--', 'LineWidth', 1.0); grid on;
xline(t_takeoff, 'k--'); xlabel('t [s]'); ylabel('[deg]');
legend('Pointing error to Bill (LOS)', 'Attitude yaw error \psi - \psi_d');
title('Yaw tracking');

figure('Name', 'Milestone M1', 'Color', 'w');
subplot(2,2,1);
plot(t_hist, err_follow_hist(1:N), 'b-', 'LineWidth', 1.5); hold on;
plot(t_hist, dist_bill_hist(1:N), 'g-', 'LineWidth', 1.0); grid on;
xline(t_takeoff, 'k--'); ylabel('[m]'); legend('||p - p_d||', 'dist. from Bill');
title('Tracking');

subplot(2,2,2);
plot(t_hist, min_dist_hist(1:N), 'r-', 'LineWidth', 1.5); hold on;
yline(0, 'k--', 'Collision'); grid on;
ylabel('Distance [m]'); title('Minimum distance from obstacles');

subplot(2,2,[3 4]);
plot(pos_bill_hist(2,1:N), pos_bill_hist(1,1:N), 'g--', 'LineWidth', 1.5); hold on;
plot(pos_drone_hist(2,1:N), pos_drone_hist(1,1:N), 'b-', 'LineWidth', 1.5);
plot(P_obs_xy(2,:), P_obs_xy(1,:), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
axis equal; grid on; xlabel('East [m]'); ylabel('North [m]');
legend('Bill trajectory', 'Drone trajectory', 'Obstacles');
title('2D fly map');
