%% MILESTONE M1 (Part 2) - Person Following with Kalman Filter (Constant Velocity)
% la posizione, velocità e assetto del quadricottero (p, dp, R, Omega) continuano 
% invece a essere letti dal simulatore (assumendo nota la stima di 
% stato interna del drone, come GPS/IMU), perché servono sia all'anello 
% di controllo sia per trasformare le misure della camera dal sistema body 
% al riferimento fisso NED.
clear; clc; close all;
rng(42); % reproducible sensor noise

% CoppeliaSim ZMQ Remote API path (automatic OS detection)
if ismac
    addpath('/Applications/coppeliaSim.app/Contents/Resources/programming/zmqRemoteApi/clients/matlab');
elseif isunix
    addpath('/home/moraz/Scaricati/CoppeliaSim_Edu_V4_10_0_rev0_Ubuntu24_04/programming/zmqRemoteApi/clients/matlab');
elseif ispc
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
quad.max_tilt = deg2rad(30);

% Attitude & outer-loop gains
quad.kR     = [0.15; 0.15; 0.25];
quad.kOmega = [0.08; 0.08; 0.10];
Kp          = 2.2;
Kd          = 3.0;
a_xy_max    = 3.0;
a_z_max     = 3.0;

%% CBF parameters (unchanged)
cbf_params.mu            = 0.48;
cbf_params.alpha         = 1.5;
cbf_params.r_drone       = 0.45;
cbf_params.d_margin      = 0.35;
cbf_params.delta1_offset = 0.55;

%% Following & smooth cornering parameters
dist_behind  = 1.7;
height_des   = 1.5;
t_takeoff    = 3.0;
t_blend      = 3.5;
wn_ref       = 2.4;
v_ref_max    = 1.5;
a_ref_max    = 2.2;

wake_offsets = linspace(-1.2, 1.2, 7);
wake_weights = [1, 2, 3, 4, 3, 2, 1];
wake_weights = wake_weights / sum(wake_weights);

cam_offset   = -pi/2;
yaw_rate_max = 1.5;
k_psi_ref    = 2.0;

%% Simulated Onboard Camera / Range Sensor parameters
sensor.sample_every    = 2;      % 1 measurement every 2 steps (10 Hz if dt=0.05s)
sensor.fov_h_deg       = 110;    % horizontal FOV [deg]
sensor.fov_v_deg       = 80;     % vertical FOV [deg]
sensor.min_range       = 0.3;    % [m]
sensor.max_range       = 12.0;   % [m]
sensor.sigma_depth     = 0.08;   % noise along optical axis (+b2) [m]
sensor.sigma_lat       = 0.04;   % horizontal lateral noise [m]
sensor.sigma_vert      = 0.04;   % vertical noise [m]
sensor.check_occlusion = false;  % set true to simulate tree LOS occlusions
sensor.obs_occ_radius  = 0.25;   % [m]

%% Start simulation
sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(45.0 / dt);

%% Kalman Filter (Constant Velocity) initialization
sigma_a  = 0.9;   % process acceleration std [m/s^2] (tuning knob)
sigma_p0 = 0.2;   % initial position std [m]
sigma_v0 = 0.6;   % initial velocity std [m/s]
kf = kf_cv_init(dt, sigma_a, sigma_p0, sigma_v0);

%% Metrics & logs
t_hist           = (0:N-1) * dt;
err_follow_hist  = zeros(1, N);
min_dist_hist    = zeros(1, N);
dist_bill_hist   = zeros(1, N);
cbf_active_hist  = zeros(1, N);
pos_drone_hist   = zeros(3, N);
pos_bill_hist    = zeros(3, N);
vel_bill_hist    = zeros(3, N);
pos_est_hist     = NaN(3, N);
vel_est_hist     = NaN(3, N);
std_pos_hist     = NaN(3, N);
std_vel_hist     = NaN(3, N);
z_meas_hist      = NaN(3, N);
meas_valid_hist  = false(1, N);
e_psi_hist       = zeros(1, N);
psi_err_los_hist = zeros(1, N);

% Static obstacles
P_obs_xy = zeros(2, num_obs);
for i = 1:num_obs
    p_obs_sim = cell2mat(sim.getObjectPosition(obs_handles(i), -1))';
    [p_obs_i, ~, ~, ~] = sim2ned(p_obs_sim, zeros(3,1), eye(3), zeros(3,1));
    P_obs_xy(:, i) = p_obs_i(1:2);
end

% Initial drone & Bill positions
p_init = cell2mat(sim.getObjectPosition(drone_h, -1))';
[p0, ~, ~, ~] = sim2ned(p_init, zeros(3,1), eye(3), zeros(3,1));

p_bill_init = cell2mat(sim.getObjectPosition(bill_h, -1))';
[p_bill_prev, ~, ~, ~] = sim2ned(p_bill_init, zeros(3,1), eye(3), zeros(3,1));

% Estimated Bill trail parameterized by curvilinear abscissa s
trail_p = zeros(2, N + 1);
trail_s = zeros(1, N + 1);
n_tr    = 0;

% 2nd-order C^2 reference filter state
p_d         = p0;
dp_d        = zeros(3, 1);
ddp_d       = zeros(3, 1);
target_prev = p0;
v_target_f  = zeros(3, 1);

psi_d     = NaN;
dpsi_d    = 0;
cbf_state = false;
switches  = 0;

for k = 1:N
    t = k * dt;

    %% 1. Quadrotor state + conversion to NED
    p_sim = cell2mat(sim.getObjectPosition(drone_h, -1))';
    [dp_sim, om_sim] = sim.getVelocity(drone_h);
    M     = reshape(cell2mat(sim.getObjectMatrix(drone_h, -1)), 4, 3)';
    R_sim = M(1:3, 1:3);

    [p, dp, R, Omega] = sim2ned(p_sim, cell2mat(dp_sim)', R_sim, cell2mat(om_sim)');

    psi_meas = atan2(R(2,1), R(1,1));
    if isnan(psi_d)
        psi_d = psi_meas;
    end

    %% 2. Ground-truth Bill position (USED ONLY BY SENSOR & METRICS!)
    p_bill_sim = cell2mat(sim.getObjectPosition(bill_h, -1))';
    [p_bill_true, ~, ~, ~] = sim2ned(p_bill_sim, zeros(3,1), eye(3), zeros(3,1));
    v_bill_true = (p_bill_true - p_bill_prev) / dt;
    p_bill_prev = p_bill_true;

    %% 3. Simulated onboard sensor + Kalman Filter update
    [z_ned, R_meas_ned, meas_valid] = simulate_target_sensor( ...
        p_bill_true, p, R, P_obs_xy, k, sensor);

    [kf, ~] = kf_cv_step(kf, z_ned, R_meas_ned, meas_valid);

    %% 4. Controller uses ONLY Kalman Filter estimates (p_bill_hat, v_bill_hat)
    P_obs_ned = [P_obs_xy; p(3) * ones(1, num_obs)];
    dists_2d  = vecnorm(P_obs_xy - p(1:2), 2, 1);

    if kf.initialized
        % divide in due vettori separati per passarli al controllore
        % posizione e velocità
        p_bill_hat = kf.x_hat(1:3);
        v_bill_hat = kf.x_hat(4:6);

        % Initialize or update estimated curvilinear wake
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

        % Smooth wake target from estimated trail
        s_d     = trail_s(n_tr) - dist_behind;
        wake_xy = [0; 0];
        for m_w = 1:length(wake_offsets)
            s_q = max(0, min(trail_s(n_tr), s_d + wake_offsets(m_w)));
            j   = find(trail_s(1:n_tr) >= s_q, 1);
            if isempty(j) || j == 1
                pt_q = trail_p(:, 1);
            else
                lam  = (s_q - trail_s(j-1)) / max(trail_s(j) - trail_s(j-1), 1e-9);
                pt_q = trail_p(:, j-1) + lam * (trail_p(:, j) - trail_p(:, j-1));
            end
            wake_xy = wake_xy + wake_weights(m_w) * pt_q;
        end

        u_xy      = max(0, min(1, (t - 0.5) / t_blend));
        sig_xy    = u_xy^3 * (10 - 15 * u_xy + 6 * u_xy^2);
        target_xy = (1 - sig_xy) * p0(1:2) + sig_xy * wake_xy;

        % Yaw LOS computed from estimated position & estimated velocity
        r_los    = p_bill_hat(1:2) - p(1:2);
        v_rel    = v_bill_hat(1:2) - dp(1:2);
        r2       = max(r_los' * r_los, 1.0);
        psi_los  = atan2(r_los(2), r_los(1)) + cam_offset;
        dpsi_los = (r_los(1) * v_rel(2) - r_los(2) * v_rel(1)) / r2;
        err_los  = atan2(sin(psi_los - psi_d), cos(psi_los - psi_d));
        if t >= 1.5
            dpsi_d = dpsi_los + k_psi_ref * err_los;
            dpsi_d = max(-yaw_rate_max, min(yaw_rate_max, dpsi_d));
            psi_d  = psi_d + dpsi_d * dt;
        else
            dpsi_d = 0;
        end

        pos_est_hist(:, k) = p_bill_hat;
        vel_est_hist(:, k) = v_bill_hat;
        std_pos_hist(:, k) = sqrt(diag(kf.P(1:3, 1:3)));
        std_vel_hist(:, k) = sqrt(diag(kf.P(4:6, 4:6)));
    else
        % Fallback before first valid camera frame: hold initial XY
        target_xy = p0(1:2);
        dpsi_d    = 0;
    end

    % Altitude reference
    u_z    = max(0, min(1, t / t_takeoff));
    sig_z  = u_z^3 * (10 - 15 * u_z + 6 * u_z^2);
    z_des  = (1 - sig_z) * p0(3) + sig_z * (-height_des);
    target = [target_xy; z_des];

    % Critically-damped 2nd-order reference filter
    if k == 1
        target_prev = target;
    end
    v_target_raw = (target - target_prev) / dt;
    target_prev  = target;
    v_target_f   = 0.75 * v_target_f + 0.25 * v_target_raw;

    a_ref = wn_ref^2 * (target - p_d) + 2 * wn_ref * (v_target_f - dp_d);
    if norm(a_ref(1:2)) > a_ref_max
        a_ref(1:2) = a_ref(1:2) * (a_ref_max / norm(a_ref(1:2)));
    end
    a_ref(3) = max(-2.0, min(2.0, a_ref(3)));

    dp_d = dp_d + a_ref * dt;
    if norm(dp_d(1:2)) > v_ref_max
        dp_d(1:2) = dp_d(1:2) * (v_ref_max / norm(dp_d(1:2)));
    end
    p_d   = p_d + dp_d * dt;
    ddp_d = a_ref;

    %% 5. Nominal PD + CBF safety filter + SE(3) attitude controller
    u_star = nominal_controller(Kp, Kd, p, dp, p_d, dp_d, ddp_d);
    if norm(u_star(1:2)) > a_xy_max
        u_star(1:2) = u_star(1:2) * (a_xy_max / norm(u_star(1:2)));
    end
    u_star(3) = max(-a_z_max, min(a_z_max, u_star(3)));

    [d_closest, idx_closest] = min(dists_2d);
    p_obs_closest = P_obs_ned(:, idx_closest);

    [u_safe, is_active] = cbf_static_analytical(p, dp, u_star, p_obs_closest, cbf_params, cbf_state);
    if is_active ~= cbf_state
        switches = switches + 1;
    end
    cbf_state = is_active;

    [T_ned, tau_ned, e_psi] = SE3_attitude_controller(R, Omega, u_safe, psi_d, dpsi_d, quad);
    [T_sim, tau_b_sim]      = ned2sim(T_ned, tau_ned);

    sim.addForceAndTorque(drone_h, (R_sim * [0; 0; T_sim])', (R_sim * tau_b_sim)');
    client.step();

    %% 6. Save metrics
    r_los_true          = p_bill_true(1:2) - p(1:2);
    psi_los_true        = atan2(r_los_true(2), r_los_true(1)) + cam_offset;
    psi_err_los_hist(k) = atan2(sin(psi_los_true - psi_meas), cos(psi_los_true - psi_meas));

    err_follow_hist(k)  = norm(p - p_d);
    min_dist_hist(k)    = d_closest - cbf_params.r_drone;
    dist_bill_hist(k)   = norm(p(1:2) - p_bill_true(1:2));
    cbf_active_hist(k)  = is_active;
    pos_drone_hist(:,k) = p;
    pos_bill_hist(:,k)  = p_bill_true;
    vel_bill_hist(:,k)  = v_bill_true;
    z_meas_hist(:,k)    = z_ned;
    meas_valid_hist(k)  = meas_valid;
    e_psi_hist(k)       = e_psi;

    if -p(3) < 0.15 && t > t_takeoff
        fprintf('Drone below 0.15 m at t = %.2f s -> stop\n', t);
        N = k; break;
    end
end

sim.stopSimulation();

%% Report & Plots
t_hist   = t_hist(1:N);
idx_post = max(1, round(t_takeoff / dt)):N;
pos_est_err = vecnorm(pos_est_hist(:, 1:N) - pos_bill_hist(:, 1:N), 2, 1);
vel_est_err = vecnorm(vel_est_hist(:, 1:N) - vel_bill_hist(:, 1:N), 2, 1);

fprintf('\n=== MILESTONE M1 (Kalman Filter CV) metrics ===\n');
fprintf('KF Position estimation RMS:          %.3f m\n', rms(pos_est_err(idx_post), 'omitnan'));
fprintf('KF Velocity estimation RMS:          %.3f m/s\n', rms(vel_est_err(idx_post), 'omitnan'));
fprintf('Valid camera measurements:           %.1f %%\n', 100 * mean(meas_valid_hist(1:N)));
fprintf('Trajectory error RMS:                %.3f m\n', rms(err_follow_hist(idx_post)));
fprintf('Minimum obstacle distance:           %.3f m (0 collisions => > 0)\n', min(min_dist_hist(1:N)));
fprintf('Pointing error to Bill RMS / max:    %.1f / %.1f deg\n', ...
    rad2deg(rms(psi_err_los_hist(idx_post))), rad2deg(max(abs(psi_err_los_hist(idx_post)))));

% Plot 1: Kalman Filter Estimation Errors & 3-sigma bounds
figure('Name', 'Kalman Filter CV Performance', 'Color', 'w');
subplot(2,1,1);
plot(t_hist, pos_est_err, 'b-', 'LineWidth', 1.5); hold on;
plot(t_hist, 3 * vecnorm(std_pos_hist(:, 1:N), 2, 1), 'r--', 'LineWidth', 1.2);
grid on; ylabel('[m]'); legend('||p_{est} - p_{true}||', '3\sigma bound');
title('Target Position Estimation Error (Kalman Filter CV)');

subplot(2,1,2);
plot(t_hist, vel_est_err, 'm-', 'LineWidth', 1.5); hold on;
plot(t_hist, 3 * vecnorm(std_vel_hist(:, 1:N), 2, 1), 'r--', 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('[m/s]'); legend('||v_{est} - v_{true}||', '3\sigma bound');
title('Target Velocity Estimation Error (Kalman Filter CV)');

% Plot 2: 2D Map (True Bill vs KF Estimate vs Measurements vs Drone)
figure('Name', 'Milestone M1 - KF Tracking Map', 'Color', 'w');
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
plot(pos_est_hist(2,1:N), pos_est_hist(1,1:N), 'c-', 'LineWidth', 1.5);
plot(z_meas_hist(2,meas_valid_hist(1:N)), z_meas_hist(1,meas_valid_hist(1:N)), 'k.', 'MarkerSize', 6);
plot(pos_drone_hist(2,1:N), pos_drone_hist(1,1:N), 'b-', 'LineWidth', 1.5);
plot(P_obs_xy(2,:), P_obs_xy(1,:), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
axis equal; grid on; xlabel('Est [m]'); ylabel('Nord [m]');
legend('Bill (true)', 'Bill (KF est.)', 'Camera meas.', 'Drone', 'Obstacles');
title('2D Fly map with Kalman Filter');