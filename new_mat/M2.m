%% MILESTONE M1 + M2 - Person Following with Kalman Filter (CV) & Dynamic CBF
% CoppeliaSim connection + KF target estimation + Static & Moving Obstacles CBF
clear; clc; close all;
rng(42); % reproducible sensor noise

% CoppeliaSim ZMQ Remote API path (automatic OS detection)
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
obs_handles = [
    sim.getObject('/Tree1');
    sim.getObject('/Tree2');
    sim.getObject('/Tree3');
    sim.getObject('/Tree4');
    sim.getObject('/Bench')
    ];
num_obs = length(obs_handles);

% --- Moving obstacles ---
dyn_obs_handles = [
    sim.getObject('/Person1')
    ];
num_dyn_obs = length(dyn_obs_handles);

%% Drone parameters
quad.m        = 0.52;
quad.g        = 9.81;
quad.J        = diag([0.0025, 0.0025, 0.0045]);
quad.T_max    = 2.0 * quad.m * quad.g;
quad.max_tilt = deg2rad(30);           % physical tilt cap [rad]

% Attitude gains [roll; pitch; yaw] (stable at dt = 50 ms)
quad.kR     = [0.15; 0.15; 0.25];
quad.kOmega = [0.08; 0.08; 0.10];

% Outer-loop PD gains + nominal acceleration saturation
Kp       = 2.2;
Kd       = 3.0;
a_xy_max = 3.0;    % [m/s^2] horizontal saturation of u_star
a_z_max  = 3.0;    % [m/s^2] vertical saturation of u_star

%% CBF parameters (with moving obstacle radius)
cbf_params.mu            = 0.8;
cbf_params.alpha         = 1.5;    % smooth damping near obstacle
cbf_params.r_drone       = 0.45;
cbf_params.d_margin      = 0.35;   % safety margin
cbf_params.delta1_offset = 0.55;   % hysteresis range
cbf_params.r_person      = 0.35;   % raggio ingombro fisico persona

%% Following & smooth cornering parameters
dist_behind  = 1.7;    % arc-length distance behind Bill along his wake [m]
height_des   = 1.5;    % target flight height [m]
t_takeoff    = 3.0;    % vertical take-off duration [s]
t_blend      = 3.5;    % C^2 horizontal blend onto Bill's wake [s]
wn_ref       = 2.4;    % 2nd-order C^2 reference filter natural freq [rad/s]
v_ref_max    = 1.5;    % max reference speed [m/s]
a_ref_max    = 2.2;    % max reference acceleration [m/s^2]

wake_offsets = linspace(-1.2, 1.2, 7);
wake_weights = [1, 2, 3, 4, 3, 2, 1];
wake_weights = wake_weights / sum(wake_weights);

cam_offset   = -pi/2;  % -pi/2 -> CoppeliaSim body +X (front) points at Bill
yaw_rate_max = 1.5;    % max yaw reference rate [rad/s]
k_psi_ref    = 2.0;    % yaw reference tracking gain [1/s]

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
sigma_a  = 0.9;   % process acceleration std [m/s^2]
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

% Storici per ostacoli mobili e diagnostica CBF
pos_dyn_hist        = zeros(3, max(1, num_dyn_obs), N);
min_dist_dyn_hist   = inf(1, N);
cbf_dyn_active_hist = zeros(1, N);
u_star_n            = zeros(1, N);
u_safe_n            = zeros(1, N);
sat_hist            = zeros(1, N);
u_star_f            = zeros(3, 1);
a_meas_n            = zeros(1, N);
h_hist              = zeros(1, N);
dp_prev             = zeros(3, 1);

% Static obstacles (read once in 2D)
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

psi_d         = NaN;
dpsi_d        = 0;
cbf_state     = false;   % hysteresis memory static CBF
cbf_dyn_state = false;   % hysteresis memory dynamic CBF
switches      = 0;

% Initialize memory to estimate moving obstacles
P_dyn_prev   = zeros(3, num_dyn_obs);
dP_dyn_filt  = zeros(3, num_dyn_obs);
ddP_dyn_filt = zeros(3, num_dyn_obs);

for i = 1:num_dyn_obs
    p_dyn_sim = cell2mat(sim.getObjectPosition(dyn_obs_handles(i), -1))';
    [p_dyn_i, ~, ~, ~] = sim2ned(p_dyn_sim, zeros(3,1), eye(3), zeros(3,1));
    P_dyn_prev(:, i) = p_dyn_i;
end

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

    %% 4. Obstacles at current drone altitude (Static + Dynamic)
    % 4a. Ostacoli statici
    P_obs_ned = [P_obs_xy; p(3) * ones(1, num_obs)];
    dists_2d  = vecnorm(P_obs_xy - p(1:2), 2, 1);

    % 4b. Ostacoli mobili (aggiornati ad ogni passo k)
    P_dyn_ned    = zeros(3, num_dyn_obs);
    dists_dyn_2d = zeros(1, num_dyn_obs);
    h_dyn_vals   = zeros(1, num_dyn_obs);

    for i = 1:num_dyn_obs
        p_dyn_sim = cell2mat(sim.getObjectPosition(dyn_obs_handles(i), -1))';
        [p_dyn_i, ~, ~, ~] = sim2ned(p_dyn_sim, zeros(3,1), eye(3), zeros(3,1));

        % Velocità filtrata dell'ostacolo mobile
        dp_dyn_raw       = (p_dyn_i - P_dyn_prev(:, i)) / dt;
        dp_dyn_raw(3)    = 0;
        dp_dyn_i         = 0.70 * dP_dyn_filt(:, i) + 0.30 * dp_dyn_raw;

        % Accelerazione filtrata dell'ostacolo mobile
        ddp_dyn_raw        = (dp_dyn_i - dP_dyn_filt(:, i)) / dt;
        ddP_dyn_filt(:, i) = 0.85 * ddP_dyn_filt(:, i) + 0.15 * ddp_dyn_raw;

        P_dyn_prev(:, i)   = p_dyn_i;
        dP_dyn_filt(:, i)  = dp_dyn_i;

        P_dyn_ned(:, i)    = p_dyn_i;
        dists_dyn_2d(i)    = norm(p(1:2) - p_dyn_i(1:2));

        % Valore barriera h per ordinare gli ostacoli mobili dal più critico
        diff_i        = p - p_dyn_i;
        d_diff_i      = dp - dp_dyn_i;
        h_dyn_vals(i) = (diff_i' * diff_i) + cbf_params.mu * (diff_i' * d_diff_i);
    end

    %% 5. Controller uses ONLY Kalman Filter estimates (p_bill_hat, v_bill_hat)
    if kf.initialized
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

    %% 6. Nominal PD + Static CBF + Dynamic CBF + SE(3) attitude controller
    u_star = nominal_controller(Kp, Kd, p, dp, p_d, dp_d, ddp_d);
    if norm(u_star(1:2)) > a_xy_max
        u_star(1:2) = u_star(1:2) * (a_xy_max / norm(u_star(1:2)));
    end
    u_star(3) = max(-a_z_max, min(a_z_max, u_star(3)));
    u_star_f  = 0.6 * u_star_f + 0.4 * u_star;
    u_star    = u_star_f;

    % Step 6a: CBF Statica
    [d_closest, idx_closest] = min(dists_2d);
    p_obs_closest = P_obs_ned(:, idx_closest);

    [u_safe_stat, is_active_stat] = cbf_static_analytical(p, dp, u_star, p_obs_closest, cbf_params, cbf_state);
    if is_active_stat ~= cbf_state
        switches = switches + 1;
    end
    cbf_state = is_active_stat;

    % Step 6b: CBF Dinamica (tutti gli ostacoli mobili, ordinati per h crescente)
    if num_dyn_obs > 0
        [~, order] = sort(h_dyn_vals);
        u_safe = u_safe_stat;
        is_active_dyn = false;
        for rep = 1:2   % 2 passate: il 2° vincolo può disturbare il 1°
            for j = order
                [u_safe, a_j] = cbf_dynamic_analytical(p, dp, u_safe, P_dyn_ned(:,j), ...
                    dP_dyn_filt(:,j), ddP_dyn_filt(:,j), cbf_params, cbf_dyn_state);
                is_active_dyn = is_active_dyn || a_j;
            end
        end
        cbf_dyn_state = is_active_dyn;
    else
        u_safe        = u_safe_stat;
        is_active_dyn = false;
    end

    % Diagnostica & saturazione dolce di sicurezza sull'uscita combinata delle CBF
    a_meas      = (dp(1:2) - dp_prev(1:2)) / dt;
    dp_prev     = dp;
    a_meas_n(k) = norm(a_meas);
    if num_dyn_obs > 0
        [~, jj]   = min(dists_dyn_2d);
        dd        = p(1:2) - P_dyn_ned(1:2, jj);
        vv        = dp(1:2) - dP_dyn_filt(1:2, jj);
        h_hist(k) = dd'*dd + cbf_params.mu*(dd'*vv) ...
            - (cbf_params.r_drone + cbf_params.r_person + cbf_params.d_margin)^2;
    end

    a_safe_max = 4.5;
    u_safe_pre = u_safe;
    if norm(u_safe(1:2)) > a_safe_max
        u_safe(1:2) = u_safe(1:2) * (a_safe_max / norm(u_safe(1:2)));
    end
    u_star_n(k) = norm(u_star(1:2));
    u_safe_n(k) = norm(u_safe(1:2));
    sat_hist(k) = norm(u_safe_pre(1:2)) > a_safe_max;

    %% 7. SE(3) attitude controller + actuation in CoppeliaSim
    [T_ned, tau_ned, e_psi] = SE3_attitude_controller(R, Omega, u_safe, psi_d, dpsi_d, quad);
    [T_sim, tau_b_sim]      = ned2sim(T_ned, tau_ned);

    sim.addForceAndTorque(drone_h, (R_sim * [0; 0; T_sim])', (R_sim * tau_b_sim)');
    client.step();

    %% 8. Save metrics
    r_los_true          = p_bill_true(1:2) - p(1:2);
    psi_los_true        = atan2(r_los_true(2), r_los_true(1)) + cam_offset;
    psi_err_los_hist(k) = atan2(sin(psi_los_true - psi_meas), cos(psi_los_true - psi_meas));

    err_follow_hist(k)  = norm(p - p_d);
    min_dist_hist(k)    = d_closest - cbf_params.r_drone;
    dist_bill_hist(k)   = norm(p(1:2) - p_bill_true(1:2));
    is_active           = is_active_stat || is_active_dyn;
    cbf_active_hist(k)  = is_active;
    pos_drone_hist(:,k) = p;
    pos_bill_hist(:,k)  = p_bill_true;
    vel_bill_hist(:,k)  = v_bill_true;
    z_meas_hist(:,k)    = z_ned;
    meas_valid_hist(k)  = meas_valid;
    if num_dyn_obs > 0
        pos_dyn_hist(:, :, k)  = P_dyn_ned;
        min_dist_dyn_hist(k)   = min(dists_dyn_2d) - (cbf_params.r_drone + cbf_params.r_person);
        cbf_dyn_active_hist(k) = is_active_dyn;
    end
    e_psi_hist(k)       = e_psi;

    if -p(3) < 0.15 && t > t_takeoff
        fprintf('Drone below 0.15 m at t = %.2f s -> stop\n', t);
        N = k; break;
    end
end

sim.stopSimulation();

%% Report & Plots
t_hist      = t_hist(1:N);
idx_post    = max(1, round(t_takeoff / dt)):N;
pos_est_err = vecnorm(pos_est_hist(:, 1:N) - pos_bill_hist(:, 1:N), 2, 1);
vel_est_err = vecnorm(vel_est_hist(:, 1:N) - vel_bill_hist(:, 1:N), 2, 1);

fprintf('\n=== MILESTONE M1 (Kalman Filter CV) metrics ===\n');
fprintf('KF Position estimation RMS:          %.3f m\n', rms(pos_est_err(idx_post), 'omitnan'));
fprintf('KF Velocity estimation RMS:          %.3f m/s\n', rms(vel_est_err(idx_post), 'omitnan'));
fprintf('Valid camera measurements:           %.1f %%\n', 100 * mean(meas_valid_hist(1:N)));
fprintf('Trajectory error RMS:                %.3f m\n', rms(err_follow_hist(idx_post)));
fprintf('Trajectory error Max:                %.3f m\n', max(err_follow_hist(idx_post)));
fprintf('Minimum static obstacle distance:    %.3f m (0 collisions => > 0)\n', min(min_dist_hist(1:N)));
fprintf('Minimum distance from Bill:          %.3f m\n', min(dist_bill_hist(idx_post)));
fprintf('Active time CBF (total):             %.1f %%\n', 100 * mean(cbf_active_hist(1:N)));
fprintf('CBF Commutation (switch):            %d (%.2f switches/s)\n', switches, switches / (N * dt));
fprintf('Yaw tracking error max (psi-psi_d):  %.1f deg\n', rad2deg(max(abs(e_psi_hist(idx_post)))));
fprintf('Pointing error to Bill RMS / max:    %.1f / %.1f deg\n', ...
    rad2deg(rms(psi_err_los_hist(idx_post))), rad2deg(max(abs(psi_err_los_hist(idx_post)))));

if num_dyn_obs > 0
    fprintf('\n=== MILESTONE M2 (Moving Obstacles) metrics ===\n');
    fprintf('Min distance moving obstacles:       %.3f m\n', min(min_dist_dyn_hist(1:N)));
    fprintf('Active time Dynamic CBF:             %.1f %%\n', 100 * mean(cbf_dyn_active_hist(1:N)));
end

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

% Plot 2: Yaw / Pointing
figure('Name', 'Yaw / pointing', 'Color', 'w');
plot(t_hist, rad2deg(psi_err_los_hist(1:N)), 'm-', 'LineWidth', 1.5); hold on;
plot(t_hist, rad2deg(e_psi_hist(1:N)), '--', 'Color', [0.0 0.45 0.74], 'LineWidth', 1.2); grid on;
xline(t_takeoff, 'k--'); xlabel('t [s]'); ylabel('[deg]');
legend('Pointing error to Bill (LOS)', 'Attitude yaw error \psi - \psi_d');
title('Yaw tracking');

% Plot 3: Combined Tracking, Static + Dynamic Obstacle Distances & 2D Map
figure('Name', 'Milestone M1 + M2 - KF & Dynamic CBF', 'Color', 'w');
subplot(2,2,1);
plot(t_hist, err_follow_hist(1:N), 'b-', 'LineWidth', 1.5); hold on;
plot(t_hist, dist_bill_hist(1:N), 'g-', 'LineWidth', 1.0); grid on;
xline(t_takeoff, 'k--'); ylabel('[m]'); legend('||p - p_d||', 'dist. from Bill');
title('Tracking');

subplot(2,2,2);
plot(t_hist, min_dist_hist(1:N), 'r-', 'LineWidth', 1.5); hold on;
if num_dyn_obs > 0
    plot(t_hist, min_dist_dyn_hist(1:N), 'm-', 'LineWidth', 1.5);
end
yline(0, '--', 'Collision', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.5); grid on;
ylabel('Distance [m]');
if num_dyn_obs > 0
    legend('Static obstacles', 'Moving obstacles', 'Collision');
else
    legend('Static obstacles', 'Collision');
end
title('Minimum distance from obstacles');

subplot(2,2,[3 4]);
plot(pos_bill_hist(2,1:N), pos_bill_hist(1,1:N), 'g--', 'LineWidth', 1.5); hold on;
plot(pos_est_hist(2,1:N), pos_est_hist(1,1:N), 'c-', 'LineWidth', 1.5);
plot(z_meas_hist(2,meas_valid_hist(1:N)), z_meas_hist(1,meas_valid_hist(1:N)), 'k.', 'MarkerSize', 6);
plot(pos_drone_hist(2,1:N), pos_drone_hist(1,1:N), 'b-', 'LineWidth', 1.5);
plot(P_obs_xy(2,:), P_obs_xy(1,:), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
leg_entries = {'Bill (true)', 'Bill (KF est.)', 'Camera meas.', 'Drone', 'Static obstacles'};

if num_dyn_obs > 0
    colors_dyn = {'m', [0.49 0.18 0.56], [0.85 0.33 0.10]};
    for i = 1:num_dyn_obs
        c_i = colors_dyn{mod(i-1, length(colors_dyn)) + 1};
        traj_e = squeeze(pos_dyn_hist(2, i, 1:N));
        traj_n = squeeze(pos_dyn_hist(1, i, 1:N));
        plot(traj_e, traj_n, '--', 'Color', c_i, 'LineWidth', 1.4);
        plot(traj_e(end), traj_n(end), 's', 'Color', c_i, 'MarkerFaceColor', c_i, 'MarkerSize', 8);
        leg_entries{end+1} = sprintf('Person%d trajectory', i);
        leg_entries{end+1} = sprintf('Person%d end', i);
    end
end
axis equal; grid on; xlabel('Est [m]'); ylabel('Nord [m]');
legend(leg_entries, 'Location', 'best');
title('2D Fly map with Kalman Filter & Moving Obstacles');
