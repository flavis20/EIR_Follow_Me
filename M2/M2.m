%% MILESTONE M2 - Moving obstacles & target estimation
% Builds on M1. The target's trajectory is now unknown: Bill's position is measured
% by a simulated onboard camera and estimated with a constant-velocity Kalman filter,
% and the controller only uses the estimate. Obstacles can now move (people):
% their velocity/acceleration are estimated online and fed to the dynamic CBF.
% Obstacles are still point-like (radius 0) and the CBF handles the closest one;
% sized obstacles, multiple obstacles and visibility are covered in M3.
clear; clc; close all;
addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'common'));
rng(42);   % reproducible sensor noise

%% CoppeliaSim ZMQ Remote API path (OS-dependent)
if ismac
    % Viola (macOS)
    addpath('/Applications/coppeliaSim.app/Contents/Resources/programming/zmqRemoteApi/clients/matlab');
elseif isunix
    % Moraz
    addpath('/home/moraz/Scaricati/CoppeliaSim_Edu_V4_10_0_rev0_Ubuntu24_04/programming/zmqRemoteApi/clients/matlab');
elseif ispc
    % Flavio, Antonio
    addpath('C:/Program Files/CoppeliaRobotics/CoppeliaSimEdu/programming/zmqRemoteApi/clients/matlab');
end

client = RemoteAPIClient();
sim    = client.require('sim');
client.setStepping(true);

%% Scene objects
drone_h = sim.getObject('/Quadcopter');
bill_h  = sim.getObject('/Bill');

% Static obstacles (trees and bench)
obs_handles = [
    sim.getObject('/Tree1');
    sim.getObject('/Tree2');
    sim.getObject('/Tree3');
    sim.getObject('/Tree4');
    sim.getObject('/Bench')
    ];
num_obs = length(obs_handles);

% Moving obstacle (person)
dyn_obs_handles = sim.getObject('/Person1');
num_dyn_obs     = length(dyn_obs_handles);
all_obs_handles = [obs_handles(:); dyn_obs_handles(:)];   % static first, then moving
num_all_obs     = num_obs + num_dyn_obs;

%% Drone parameters
quad.m        = 0.52;
quad.g        = 9.81;
quad.J        = diag([0.0025, 0.0025, 0.0045]);
quad.T_max    = 2.0 * quad.m * quad.g;
quad.max_tilt = deg2rad(25);           % physical tilt cap [rad]

% Attitude gains [roll; pitch; yaw] (near-deadbeat discrete poles at dt = 50 ms)
quad.kR     = [0.12; 0.12; 0.18];
quad.kOmega = [0.055; 0.055; 0.075];

% Outer-loop PD gains and nominal acceleration saturation
Kp       = 1.6;
Kd       = 2.8;
a_xy_max = 3.0;    % [m/s^2] horizontal saturation of u_star
a_z_max  = 3.0;    % [m/s^2] vertical saturation of u_star
a_safe_max = 4.5;  % [m/s^2] final saturation of the CBF output

%% CBF parameters (static/moving behaviour blended from the estimated obstacle speed)
cbf_params.mu              = 0.95;   % anticipation for moving obstacles
cbf_params.alpha           = 1.6;    % damping for moving obstacles
cbf_params.mu_static       = 0.50;   % anticipation for stationary obstacles
cbf_params.alpha_static    = 1.5;    % damping for stationary obstacles
cbf_params.v_obs_low       = 0.03;   % [m/s] below this speed an obstacle is treated as static
cbf_params.v_obs_high      = 0.25;   % [m/s] above this speed full dynamic anticipation is used
cbf_params.r_drone         = 0.45;   % [m]
cbf_params.d_margin        = 0.55;   % [m] margin for moving obstacles (compensates tilt lag)
cbf_params.d_margin_static = 0.35;   % [m] margin for static obstacles
cbf_params.delta1_offset   = 0.55;   % hysteresis range
cbf_params.viol_hyst       = 0.25;   % deadband of the hysteresis
r_obs_point                = 0;      % obstacles are point-like in M2 [m]

%% Following & smooth cornering parameters
dist_behind  = 1.7;    % arc-length distance behind Bill along his wake [m]
height_des   = 1.5;    % target flight height [m]
t_takeoff    = 3.0;    % vertical take-off duration [s]
t_blend      = 3.5;    % C^2 horizontal blend onto Bill's wake [s]
wn_ref       = 1.7;    % natural frequency of the 2nd-order reference filter [rad/s]
v_ref_max    = 1.45;   % max reference speed [m/s]
a_ref_max    = 1.5;    % max reference acceleration [m/s^2]
max_ref_lead = 0.90;   % [m] anti-windup tether: max distance of p_d from the drone

wake_offsets = linspace(-1.2, 1.2, 7);
wake_weights = [1, 2, 3, 4, 3, 2, 1];
wake_weights = wake_weights / sum(wake_weights);

cam_offset   = -pi/2;  % body +X (camera front) must point at Bill
yaw_rate_max = 1.5;    % max yaw reference rate [rad/s]
k_psi_ref    = 1.6;    % yaw reference tracking gain [1/s]

%% Simulated onboard camera
sensor.sample_every    = 2;      % one frame every 2 steps (10 Hz at dt = 0.05 s)
sensor.fov_h_deg       = 110;    % horizontal FOV [deg]
sensor.fov_v_deg       = 80;     % vertical FOV [deg]
sensor.min_range       = 0.3;    % [m]
sensor.max_range       = 12.0;   % [m]
sensor.sigma_depth     = 0.08;   % noise along the optical axis [m]
sensor.sigma_lat       = 0.04;   % lateral noise [m]
sensor.sigma_vert      = 0.04;   % vertical noise [m]
sensor.check_occlusion = false;  % M2: no measurement dropouts (occlusions handled in M3)
sensor.obs_occ_radius  = 0.22;   % unused here (no occluders passed to the sensor)
sensor.z_bill_vis      = 1.0;    % [m] height of Bill's torso centre
sensor.cam_pitch_deg   = 20;     % [deg] downward camera tilt

%% Start simulation
sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(45.0 / dt);

%% Kalman filter (constant velocity)
sigma_a  = 0.65;  % process noise: acceleration std [m/s^2]
sigma_p0 = 0.2;   % initial position std [m]
sigma_v0 = 0.6;   % initial velocity std [m/s]
kf = kf_cv_init(dt, sigma_a, sigma_p0, sigma_v0);

%% Metrics & logs
t_hist           = (0:N-1) * dt;
err_follow_hist  = zeros(1, N);
min_dist_hist    = zeros(1, N);   % to static obstacles
min_dist_dyn_hist = inf(1, N);    % to people
dist_bill_hist   = zeros(1, N);
cbf_active_hist  = zeros(1, N);
visible_hist     = false(1, N);   % target inside FOV and range
pos_drone_hist   = zeros(3, N);
pos_bill_hist    = zeros(3, N);
vel_bill_hist    = zeros(3, N);
pos_dyn_hist     = zeros(3, N);
pos_est_hist     = NaN(3, N);
vel_est_hist     = NaN(3, N);
std_pos_hist     = NaN(3, N);
std_vel_hist     = NaN(3, N);
z_meas_hist      = NaN(3, N);
meas_valid_hist  = false(1, N);
e_psi_hist       = zeros(1, N);
psi_err_los_hist = zeros(1, N);

%% Initial conditions
P_obs_xy = zeros(2, num_obs);   % static obstacles (read once, XY only)
for i = 1:num_obs
    p_obs_i        = get_position_ned(sim, obs_handles(i));
    P_obs_xy(:, i) = p_obs_i(1:2);
end

p0          = get_position_ned(sim, drone_h);
p_bill_prev = get_position_ned(sim, bill_h);

% Estimated trail of Bill (built from the KF estimate), parameterized by arc length s
trail_p = zeros(2, N + 1);
trail_s = zeros(1, N + 1);
n_tr    = 0;

% 2nd-order C^2 reference filter state
p_d         = p0;
dp_d        = zeros(3, 1);
ddp_d       = zeros(3, 1);
target_prev = p0;
v_target_f  = zeros(3, 1);
a_ref_f     = zeros(3, 1);

psi_d     = NaN;
dpsi_d    = 0;
cbf_state = false;   % CBF hysteresis memory
switches  = 0;

% Online velocity/acceleration estimation for all obstacles
P_all_prev   = zeros(3, num_all_obs);
dP_all_filt  = zeros(3, num_all_obs);
ddP_all_filt = zeros(3, num_all_obs);
for i = 1:num_all_obs
    P_all_prev(:, i) = get_position_ned(sim, all_obs_handles(i));
end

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

    %% 2. Ground-truth Bill (used ONLY by the sensor model and the metrics)
    p_bill_true = get_position_ned(sim, bill_h);
    v_bill_true = (p_bill_true - p_bill_prev) / dt;
    p_bill_prev = p_bill_true;

    %% 3. Obstacle state estimation (finite differences with low-pass filtering)
    P_all_ned = zeros(3, num_all_obs);
    dists_all = zeros(1, num_all_obs);
    for i = 1:num_all_obs
        p_o_i = get_position_ned(sim, all_obs_handles(i));

        dp_o_raw           = (p_o_i - P_all_prev(:, i)) / dt;
        dp_o_raw(3)        = 0;   % obstacles move on the ground plane
        dp_o_i             = 0.50 * dP_all_filt(:, i) + 0.50 * dp_o_raw;
        ddp_o_raw          = (dp_o_i - dP_all_filt(:, i)) / dt;
        ddP_all_filt(:, i) = 0.85 * ddP_all_filt(:, i) + 0.15 * ddp_o_raw;

        P_all_prev(:, i)   = p_o_i;
        dP_all_filt(:, i)  = dp_o_i;

        p_o_i(3)           = p(3);   % place the obstacle at the drone altitude (2D avoidance)
        P_all_ned(:, i)    = p_o_i;
        dists_all(i)       = norm(p(1:2) - p_o_i(1:2));
    end
    P_dyn_ned = P_all_ned(:, num_obs+1:end);

    %% 4. Simulated onboard camera + Kalman filter
    % No occluders are passed to the sensor in M2: only range and FOV limit visibility.
    [z_ned, R_meas_ned, meas_valid, sens_status] = simulate_target_sensor( ...
        p_bill_true, p, R, zeros(2, 0), k, sensor, [], []);

    [kf, ~] = kf_cv_step(kf, z_ned, R_meas_ned, meas_valid);

    %% 5. Reference generation: the controller uses ONLY the KF estimate of Bill
    if kf.initialized
        p_bill_hat = kf.x_hat(1:3);
        v_bill_hat = kf.x_hat(4:6);

        % 5a. Update the estimated trail (a point every 3 cm)
        if n_tr == 0
            n_tr = 1;
            trail_p(:, 1) = p_bill_hat(1:2);
            trail_s(1)    = 0;
        else
            d_new = norm(p_bill_hat(1:2) - trail_p(:, n_tr));
            if d_new > 0.03
                n_tr = n_tr + 1;
                trail_p(:, n_tr) = p_bill_hat(1:2);
                trail_s(n_tr)    = trail_s(n_tr - 1) + d_new;
            end
        end

        % 5b. Smooth wake target, blended in from the initial position
        wake_xy   = wake_target_xy(trail_p, trail_s, n_tr, dist_behind, wake_offsets, wake_weights);
        sig_xy    = quintic_blend((t - 0.5) / t_blend);
        target_xy = (1 - sig_xy) * p0(1:2) + sig_xy * wake_xy;

        % 5c. Yaw reference: LOS to the estimated Bill + rate feedforward
        r_los    = p_bill_hat(1:2) - p(1:2);
        v_rel    = v_bill_hat(1:2) - dp(1:2);
        r2       = max(r_los' * r_los, 1.0);
        psi_los  = atan2(r_los(2), r_los(1)) + cam_offset;
        dpsi_los = (r_los(1) * v_rel(2) - r_los(2) * v_rel(1)) / r2;
        err_los  = wrap_angle(psi_los - psi_d);
        if t >= 1.5
            dpsi_cmd = dpsi_los + k_psi_ref * err_los;
            dpsi_cmd = max(-yaw_rate_max, min(yaw_rate_max, dpsi_cmd));
            dpsi_d   = 0.75 * dpsi_d + 0.25 * dpsi_cmd;
            psi_d    = psi_d + dpsi_d * dt;
        else
            dpsi_d = 0;
        end

        pos_est_hist(:, k) = p_bill_hat;
        vel_est_hist(:, k) = v_bill_hat;
        std_pos_hist(:, k) = sqrt(diag(kf.P(1:3, 1:3)));
        std_vel_hist(:, k) = sqrt(diag(kf.P(4:6, 4:6)));
    else
        % Before the first valid camera frame: hold the initial XY position
        target_xy = p0(1:2);
        dpsi_d    = 0;
    end

    % Altitude reference: smooth take-off
    sig_z  = quintic_blend(t / t_takeoff);
    z_des  = (1 - sig_z) * p0(3) + sig_z * (-height_des);
    target = [target_xy; z_des];

    % 2nd-order reference filter -> smooth p_d, dp_d and feedforward ddp_d
    if k == 1
        target_prev = target;
    end
    v_target_raw = (target - target_prev) / dt;
    target_prev  = target;
    v_target_f   = 0.90 * v_target_f + 0.10 * v_target_raw;

    a_ref = wn_ref^2 * (target - p_d) + 2 * wn_ref * (v_target_f - dp_d);
    a_ref(1:2) = saturate_norm(a_ref(1:2), a_ref_max);
    a_ref(3)   = max(-2.0, min(2.0, a_ref(3)));
    a_ref_f    = 0.75 * a_ref_f + 0.25 * a_ref;

    dp_d = dp_d + a_ref_f * dt;
    dp_d(1:2) = saturate_norm(dp_d(1:2), v_ref_max);
    p_d   = p_d + dp_d * dt;
    ddp_d = a_ref_f;

    % Anti-windup: keep p_d from running ahead while the CBF slows the drone down
    if t >= t_takeoff
        e_lead = p_d(1:2) - p(1:2);
        if norm(e_lead) > max_ref_lead
            p_d(1:2)   = p(1:2) + max_ref_lead * (e_lead / norm(e_lead));
            dp_d(1:2)  = 0.7 * dp_d(1:2) + 0.3 * dp(1:2);
            ddp_d(1:2) = 0.3 * ddp_d(1:2);
        end
    end

    %% 6. Nominal PD controller + dynamic CBF on the closest obstacle
    u_star = nominal_controller(Kp, Kd, p, dp, p_d, dp_d, ddp_d);
    u_star(1:2) = saturate_norm(u_star(1:2), a_xy_max);
    u_star(3)   = max(-a_z_max, min(a_z_max, u_star(3)));

    [~, j] = min(dists_all);
    [u_safe, is_active] = cbf_dynamic_analytical(p, dp, u_star, ...
        P_all_ned(:, j), dP_all_filt(:, j), ddP_all_filt(:, j), cbf_params, cbf_state, r_obs_point);
    if is_active ~= cbf_state
        switches = switches + 1;
    end
    cbf_state = is_active;
    u_safe(1:2) = saturate_norm(u_safe(1:2), a_safe_max);

    %% 7. SE(3) attitude controller + actuation in CoppeliaSim
    [T_ned, tau_ned, e_psi] = SE3_attitude_controller(R, Omega, u_safe, psi_d, dpsi_d, quad);
    [T_sim, tau_b_sim]      = ned2sim(T_ned, tau_ned);

    sim.addForceAndTorque(drone_h, (R_sim * [0; 0; T_sim])', (R_sim * tau_b_sim)');
    client.step();

    %% 8. Save metrics
    r_los_true          = p_bill_true(1:2) - p(1:2);
    psi_los_true        = atan2(r_los_true(2), r_los_true(1)) + cam_offset;
    psi_err_los_hist(k) = wrap_angle(psi_los_true - psi_meas);

    err_follow_hist(k)   = norm(p - p_d);
    min_dist_hist(k)     = min(dists_all(1:num_obs)) - cbf_params.r_drone;
    min_dist_dyn_hist(k) = min(dists_all(num_obs+1:end)) - cbf_params.r_drone;
    dist_bill_hist(k)    = norm(p(1:2) - p_bill_true(1:2));
    cbf_active_hist(k)   = is_active;
    visible_hist(k)      = sens_status.visible;
    pos_drone_hist(:,k)  = p;
    pos_bill_hist(:,k)   = p_bill_true;
    vel_bill_hist(:,k)   = v_bill_true;
    pos_dyn_hist(:,k)    = P_dyn_ned(:, 1);
    z_meas_hist(:,k)     = z_ned;
    meas_valid_hist(k)   = meas_valid;
    e_psi_hist(k)        = e_psi;

    % Safety stop if the drone crashes
    if -p(3) < 0.15 && t > t_takeoff
        fprintf('Drone below 0.15 m at t = %.2f s -> stop\n', t);
        N = k; break;
    end
end

sim.stopSimulation();

%% Report
t_hist      = t_hist(1:N);
idx_post    = max(1, round(t_takeoff / dt)):N;   % samples after take-off
pos_est_err = vecnorm(pos_est_hist(:, 1:N) - pos_bill_hist(:, 1:N), 2, 1);
vel_est_err = vecnorm(vel_est_hist(:, 1:N) - vel_bill_hist(:, 1:N), 2, 1);

fprintf('\n=== MILESTONE M2 metrics ===\n');
fprintf('Following error RMS / max:           %.3f / %.3f m\n', ...
    rms(err_follow_hist(idx_post)), max(err_follow_hist(idx_post)));
fprintf('Target in view:                      %.1f %%\n', 100 * mean(visible_hist(idx_post)));
fprintf('Min distance static obstacles:       %.3f m (0 collisions => > 0)\n', min(min_dist_hist(1:N)));
fprintf('Min distance people:                 %.3f m\n', min(min_dist_dyn_hist(1:N)));
fprintf('Min distance from Bill:              %.3f m\n', min(dist_bill_hist(idx_post)));
fprintf('CBF active time:                     %.1f %%\n', 100 * mean(cbf_active_hist(1:N)));
fprintf('CBF switches:                        %d (%.2f switches/s)\n', switches, switches / (N * dt));
fprintf('KF position estimation RMS:          %.3f m\n', rms(pos_est_err(idx_post), 'omitnan'));
fprintf('KF velocity estimation RMS:          %.3f m/s\n', rms(vel_est_err(idx_post), 'omitnan'));
fprintf('Valid camera measurements:           %.1f %%\n', 100 * mean(meas_valid_hist(1:N)));
fprintf('Yaw tracking error max (psi-psi_d):  %.1f deg\n', rad2deg(max(abs(e_psi_hist(idx_post)))));
fprintf('Pointing error to Bill RMS / max:    %.1f / %.1f deg\n', ...
    rad2deg(rms(psi_err_los_hist(idx_post))), rad2deg(max(abs(psi_err_los_hist(idx_post)))));

%% Plots
figure('Name', 'Kalman Filter CV Performance', 'Color', 'w');
subplot(2,1,1);
plot(t_hist, pos_est_err, 'b-', 'LineWidth', 1.5); hold on;
plot(t_hist, 3 * vecnorm(std_pos_hist(:, 1:N), 2, 1), 'r--', 'LineWidth', 1.2);
grid on; ylabel('[m]'); legend('||p_{est} - p_{true}||', '3\sigma bound');
title('Target position estimation error');
subplot(2,1,2);
plot(t_hist, vel_est_err, 'm-', 'LineWidth', 1.5); hold on;
plot(t_hist, 3 * vecnorm(std_vel_hist(:, 1:N), 2, 1), 'r--', 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('[m/s]'); legend('||v_{est} - v_{true}||', '3\sigma bound');
title('Target velocity estimation error');

figure('Name', 'Milestone M2', 'Color', 'w');
subplot(2,2,1);
plot(t_hist, err_follow_hist(1:N), 'b-', 'LineWidth', 1.5); hold on;
plot(t_hist, dist_bill_hist(1:N), 'g-', 'LineWidth', 1.0); grid on;
xline(t_takeoff, 'k--'); ylabel('[m]'); legend('||p - p_d||', 'dist. from Bill');
title('Tracking');

subplot(2,2,2);
plot(t_hist, min_dist_hist(1:N), 'r-', 'LineWidth', 1.5); hold on;
plot(t_hist, min_dist_dyn_hist(1:N), 'm-', 'LineWidth', 1.5);
yline(0, '--', 'Collision', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.5); grid on;
ylabel('Distance [m]'); legend('Static obstacles', 'People', 'Collision');
title('Minimum distance from obstacles');

subplot(2,2,[3 4]);
plot(pos_bill_hist(2,1:N), pos_bill_hist(1,1:N), 'g--', 'LineWidth', 1.5); hold on;
plot(pos_est_hist(2,1:N), pos_est_hist(1,1:N), 'c-', 'LineWidth', 1.5);
plot(z_meas_hist(2,meas_valid_hist(1:N)), z_meas_hist(1,meas_valid_hist(1:N)), 'k.', 'MarkerSize', 6);
plot(pos_drone_hist(2,1:N), pos_drone_hist(1,1:N), 'b-', 'LineWidth', 1.5);
plot(P_obs_xy(2,:), P_obs_xy(1,:), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
plot(pos_dyn_hist(2,1:N), pos_dyn_hist(1,1:N), 'm--', 'LineWidth', 1.4);
axis equal; grid on; xlabel('East [m]'); ylabel('North [m]');
legend('Bill (true)', 'Bill (KF est.)', 'Camera meas.', 'Drone', 'Static obstacles', 'Person1', 'Location', 'best');
title('2D fly map');
