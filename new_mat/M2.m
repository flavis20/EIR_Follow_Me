%% MILESTONE M2 - Person Following with Kalman Filter (CV) & Dynamic CBF
% CoppeliaSim connection + KF target estimation + Static & Moving Obstacles CBF
clear; clc; close all;
rng(42); % reproducible sensor noise
cbf_mode = 'qp';   %CBF-QP con quadprog
%cbf_mode = 'analytical'; %closed form with isteresis
vis_cbf_enable = true;   % Twist M3: true = Visibility CBF attiva | false = baseline
%vis_cbf_enable = false; %visibility disattiva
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
    sim.getObject('/Bench');
    %sim.getObject('/Person2')
    ];
num_obs = length(obs_handles);

% --- Moving obstacles ---
dyn_obs_handles = [
    sim.getObject('/Person1');
    %sim.getObject('/Person3');
    ];
num_dyn_obs     = length(dyn_obs_handles);
all_obs_handles = [obs_handles(:); dyn_obs_handles(:)];

%% Drone parameters
quad.m        = 0.52;
quad.g        = 9.81;
quad.J        = diag([0.0025, 0.0025, 0.0045]);
quad.T_max    = 2.0 * quad.m * quad.g;
quad.max_tilt = deg2rad(25);           % physical tilt cap [rad] (smoother flight)

% Attitude gains [roll; pitch; yaw] (near-deadbeat positive discrete poles at dt = 50 ms)
quad.kR     = [0.12; 0.12; 0.18];
quad.kOmega = [0.055; 0.055; 0.075];

% Outer-loop PD gains + nominal acceleration saturation (overdamped cruise)
Kp       = 1.6;
Kd       = 2.8;
a_xy_max = 3.0;    % [m/s^2] horizontal saturation of u_star
a_z_max  = 3.0;    % [m/s^2] vertical saturation of u_star

%% CBF parameters (unified & automatic static/moving classification)
cbf_params.mu              = 0.95;   % anticipation for moving obstacles
cbf_params.alpha           = 1.6;    % damping for moving obstacles
cbf_params.mu_static       = 0.50;   % anticipation for stationary obstacles
cbf_params.alpha_static    = 1.5;    % damping for stationary obstacles
cbf_params.v_obs_low       = 0.03;   % [m/s] sotto questa soglia l'ostacolo è considerato statico
cbf_params.v_obs_high      = 0.25;   % [m/s] sopra questa soglia piena anticipazione dinamica
cbf_params.r_drone         = 0.45;
cbf_params.d_margin        = 0.55;   % safety margin for moving obstacles (compensates tilt lag)
cbf_params.d_margin_static = 0.20;   % safety margin for stationary cylinders (0.45+0.22+0.20 = 0.87 m)
cbf_params.delta1_offset   = 0.55;   % hysteresis range
cbf_params.r_tree          = 0.22;   % physical tree trunk/occlusion radius [m]
cbf_params.r_bench         = 0.35;   % physical bench radius [m]
cbf_params.r_person        = 0.35;   % physical person radius [m]
cbf_params.viol_hyst       = 0.25;   % violation hysteresis deadband
cbf_params.p_slack         = 1e4;    % penalità slack collisione nella CBF-QP
% Visibility CBF (Twist M3) parameters
cbf_params.mu_vis          = 0.65;   % anticipation for LOS occlusion avoidance
cbf_params.alpha_vis       = 1.5;    % damping for LOS barrier
cbf_params.margin_vis      = 0.15;   % extra visual clearance around cylinder [m]
cbf_params.p_slack_vis     = 25;     % soft slack penalty (calibrated for ||a_v|| <= 1)
cbf_params.z_bill_vis      = 1.0;    % height of Bill's torso center [m]
a_vis_max                  = 1.2;    % [m/s^2] authority cap for Visibility CBF (analytical)
a_safe_max                 = 4.5;    % [m/s^2] limite di sicurezza uscita CBF

r_obs_static = repmat(cbf_params.r_tree, 1, num_obs);
h_obs_static = repmat(4.0, 1, num_obs);
if num_obs >= 5
    r_obs_static(5) = cbf_params.r_bench;
    h_obs_static(5) = 0.90;
end
r_obs_dyn   = cbf_params.r_person * ones(1, num_dyn_obs);
h_obs_dyn   = 1.75 * ones(1, num_dyn_obs);
r_obs_all   = [r_obs_static, r_obs_dyn];
h_obs_all   = [h_obs_static, h_obs_dyn];
num_all_obs = num_obs + num_dyn_obs;

%% Following & smooth cornering parameters
dist_behind  = 1.7;    % arc-length distance behind Bill along his wake [m]
height_des   = 1.5;    % target flight height [m]
t_takeoff    = 3.0;    % vertical take-off duration [s]
t_blend      = 3.5;    % C^2 horizontal blend onto Bill's wake [s]
wn_ref       = 1.7;    % 2nd-order C^2 reference filter natural freq [rad/s]
v_ref_max    = 1.45;   % max reference speed [m/s]
a_ref_max    = 1.5;    % max reference acceleration [m/s^2] (gentler recovery)
max_ref_lead = 0.90;   % [m] anti-windup tether on p_d

wake_offsets = linspace(-1.2, 1.2, 7);
wake_weights = [1, 2, 3, 4, 3, 2, 1];
wake_weights = wake_weights / sum(wake_weights);

cam_offset   = -pi/2;  % -pi/2 -> CoppeliaSim body +X (front) points at Bill
yaw_rate_max = 1.5;    % max yaw reference rate [rad/s]
k_psi_ref    = 1.6;    % yaw reference tracking gain [1/s]

%% Simulated Onboard Camera / Range Sensor parameters
sensor.sample_every    = 2;      % 1 measurement every 2 steps (10 Hz if dt=0.05s)
sensor.fov_h_deg       = 110;    % horizontal FOV [deg]
sensor.fov_v_deg       = 80;     % vertical FOV [deg]
sensor.min_range       = 0.3;    % [m]
sensor.max_range       = 12.0;   % [m]
sensor.sigma_depth     = 0.08;   % noise along optical axis (+b2) [m]
sensor.sigma_lat       = 0.04;   % horizontal lateral noise [m]
sensor.sigma_vert      = 0.04;   % vertical noise [m]
sensor.check_occlusion = true;   % Twist M3: true = dropout reali su occlusioni/FOV
sensor.obs_occ_radius  = 0.22;   % [m] default fallback radius
sensor.z_bill_vis      = 1.0;    % [m] Bill torso center height
sensor.cam_pitch_deg   = 20;     % [deg] downward camera tilt

%% Start simulation
sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(45.0 / dt);

%% Kalman Filter (Constant Velocity) initialization
sigma_a  = 0.65;  % process acceleration std [m/s^2] (cleaner velocity estimate)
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
t_cbf_hist          = zeros(1, N);
u_diff_hist         = zeros(1, N);
slack_hist          = zeros(1, N);
visible_hist        = false(1, N);
occluded_hist       = false(1, N);
los_clear_hist      = inf(1, N);
vis_active_hist     = false(1, N);
a_ref_f             = zeros(3, 1);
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
cbf_states    = false(1, num_all_obs);   % per-obstacle hysteresis memory
switches      = 0;

% Initialize memory to estimate ALL obstacles online (no static/moving flag)
P_all_prev   = zeros(3, num_all_obs);
dP_all_filt  = zeros(3, num_all_obs);
ddP_all_filt = zeros(3, num_all_obs);

for i = 1:num_all_obs
    p_o_sim = cell2mat(sim.getObjectPosition(all_obs_handles(i), -1))';
    [p_o_i, ~, ~, ~] = sim2ned(p_o_sim, zeros(3,1), eye(3), zeros(3,1));
    P_all_prev(:, i) = p_o_i;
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

    %% 3. Obstacles state estimation (unified: needed by sensor occlusions & CBF)
    P_all_ned = zeros(3, num_all_obs);
    dists_all = zeros(1, num_all_obs);

    for i = 1:num_all_obs
        p_o_sim = cell2mat(sim.getObjectPosition(all_obs_handles(i), -1))';
        [p_o_i, ~, ~, ~] = sim2ned(p_o_sim, zeros(3,1), eye(3), zeros(3,1));

        dp_o_raw           = (p_o_i - P_all_prev(:, i)) / dt;
        dp_o_raw(3)        = 0;
        dp_o_i             = 0.50 * dP_all_filt(:, i) + 0.50 * dp_o_raw;
        ddp_o_raw          = (dp_o_i - dP_all_filt(:, i)) / dt;
        ddP_all_filt(:, i) = 0.85 * ddP_all_filt(:, i) + 0.15 * ddp_o_raw;

        P_all_prev(:, i)   = p_o_i;
        dP_all_filt(:, i)  = dp_o_i;

        p_o_i(3)           = p(3);
        P_all_ned(:, i)    = p_o_i;
        dists_all(i)       = norm(p(1:2) - p_o_i(1:2));
    end
    dists_2d = dists_all(1:num_obs);
    if num_dyn_obs > 0
        P_dyn_ned    = P_all_ned(:, num_obs+1:end);
        dP_dyn_filt  = dP_all_filt(:, num_obs+1:end);
        dists_dyn_2d = dists_all(num_obs+1:end);
    end

    %% 4. Simulated onboard sensor (3D cylinder occlusions & FOV) + Kalman Filter
    [z_ned, R_meas_ned, meas_valid, sens_status] = simulate_target_sensor( ...
        p_bill_true, p, R, P_all_ned(1:2, :), k, sensor, r_obs_all, h_obs_all);

    [kf, ~] = kf_cv_step(kf, z_ned, R_meas_ned, meas_valid);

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
    v_target_f   = 0.90 * v_target_f + 0.10 * v_target_raw;

    a_ref = wn_ref^2 * (target - p_d) + 2 * wn_ref * (v_target_f - dp_d);
    if norm(a_ref(1:2)) > a_ref_max
        a_ref(1:2) = a_ref(1:2) * (a_ref_max / norm(a_ref(1:2)));
    end
    a_ref(3) = max(-2.0, min(2.0, a_ref(3)));
    a_ref_f  = 0.75 * a_ref_f + 0.25 * a_ref;

    dp_d = dp_d + a_ref_f * dt;
    if norm(dp_d(1:2)) > v_ref_max
        dp_d(1:2) = dp_d(1:2) * (v_ref_max / norm(dp_d(1:2)));
    end
    p_d   = p_d + dp_d * dt;
    ddp_d = a_ref_f;

    % Anti-windup: prevent p_d from running far ahead while the drone is slowed by CBF
    if t >= t_takeoff
        e_lead = p_d(1:2) - p(1:2);
        if norm(e_lead) > max_ref_lead
            p_d(1:2)   = p(1:2) + max_ref_lead * (e_lead / norm(e_lead));
            dp_d(1:2)  = 0.7 * dp_d(1:2) + 0.3 * dp(1:2);
            ddp_d(1:2) = 0.3 * ddp_d(1:2);
        end
    end

    %% 6. Nominal PD + Unified automatic CBF + SE(3) attitude controller
    u_star = nominal_controller(Kp, Kd, p, dp, p_d, dp_d, ddp_d);
    if norm(u_star(1:2)) > a_xy_max
        u_star(1:2) = u_star(1:2) * (a_xy_max / norm(u_star(1:2)));
    end
    u_star(3) = max(-a_z_max, min(a_z_max, u_star(3)));

    % Step 6: CBF Unificata ('analytical' vs 'qp') + Visibility CBF (Twist M3)
    if vis_cbf_enable && kf.initialized
        [A_vis, b_vis, ~, ~] = cbf_visibility_constraints(p, dp, p_bill_hat, v_bill_hat, ...
            P_all_ned, dP_all_filt, ddP_all_filt, r_obs_all, h_obs_all, cbf_params, u_star(1:2));
    else
        A_vis = zeros(0, 2);
        b_vis = zeros(0, 1);
    end

    t_cbf_tic = tic;
    if strcmpi(cbf_mode, 'qp')
        [u_safe, new_states, slack_val, is_vis_active] = cbf_qp(p, dp, u_star, ...
            P_all_ned, dP_all_filt, ddP_all_filt, r_obs_all, cbf_params, a_safe_max, A_vis, b_vis);
    else
        % Modalità analitica: Visibility CBF (soft) PRIMA, Collision CBF (hard) DOPO
        u_pre         = u_star;
        is_vis_active = false;
        for m_v = 1:size(A_vis, 1)
            av     = A_vis(m_v, :)';
            viol_v = b_vis(m_v) - av' * u_pre(1:2);
            if viol_v > 0
                u_v = (viol_v / (av' * av + 1 / cbf_params.p_slack_vis)) * av;
                if norm(u_v) > a_vis_max
                    u_v = u_v * (a_vis_max / norm(u_v));
                end
                u_pre(1:2)    = u_pre(1:2) + u_v;
                is_vis_active = true;
            end
        end

        h_bar_all = zeros(1, num_all_obs);
        for i = 1:num_all_obs
            di    = p(1:2) - P_all_ned(1:2, i);
            ddi   = dp(1:2) - dP_all_filt(1:2, i);
            v_obs = norm(dP_all_filt(1:2, i));
            s_raw = max(0, min(1, (v_obs - cbf_params.v_obs_low) / max(cbf_params.v_obs_high - cbf_params.v_obs_low, 1e-3)));
            s_dyn = s_raw^2 * (3 - 2 * s_raw);
            mu_i  = (1 - s_dyn) * cbf_params.mu_static + s_dyn * cbf_params.mu;
            dm_i  = (1 - s_dyn) * cbf_params.d_margin_static + s_dyn * cbf_params.d_margin;
            dmi   = cbf_params.r_drone + r_obs_all(i) + dm_i;
            h_bar_all(i) = (di' * di) + mu_i * (di' * ddi) - dmi^2;
        end
        [~, order] = sort(h_bar_all);

        u_safe     = u_pre;
        new_states = false(1, num_all_obs);
        for rep = 1:2   % 2 passate: un vincolo successivo può perturbare il precedente
            for j = order
                was_j = cbf_states(j) || new_states(j);
                [u_safe, a_j] = cbf_dynamic_analytical(p, dp, u_safe, ...
                    P_all_ned(:, j), dP_all_filt(:, j), ddP_all_filt(:, j), ...
                    cbf_params, was_j, r_obs_all(j));
                new_states(j) = new_states(j) || a_j;
            end
        end
        slack_val = 0;
    end
    t_cbf_hist(k)      = toc(t_cbf_tic);
    slack_hist(k)      = slack_val;
    vis_active_hist(k) = is_vis_active;
    switches       = switches + sum(new_states ~= cbf_states);
    cbf_states     = new_states;
    is_active_stat = any(cbf_states(1:num_obs));
    is_active_dyn  = any(cbf_states(num_obs+1:end));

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

    u_safe_pre = u_safe;
    if norm(u_safe(1:2)) > a_safe_max
        u_safe(1:2) = u_safe(1:2) * (a_safe_max / norm(u_safe(1:2)));
    end
    u_star_n(k)    = norm(u_star(1:2));
    u_safe_n(k)    = norm(u_safe(1:2));
    u_diff_hist(k) = norm(u_safe(1:2) - u_star(1:2));
    sat_hist(k)    = norm(u_safe_pre(1:2)) > a_safe_max;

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
    min_dist_hist(k)    = min(dists_2d - (cbf_params.r_drone + r_obs_static));
    dist_bill_hist(k)   = norm(p(1:2) - p_bill_true(1:2));
    is_active           = is_active_stat || is_active_dyn;
    cbf_active_hist(k)  = is_active;
    pos_drone_hist(:,k) = p;
    pos_bill_hist(:,k)  = p_bill_true;
    vel_bill_hist(:,k)  = v_bill_true;
    z_meas_hist(:,k)    = z_ned;
    meas_valid_hist(k)  = meas_valid;
    visible_hist(k)     = sens_status.visible;
    occluded_hist(k)    = sens_status.occluded;
    los_clear_hist(k)   = sens_status.min_los_clear;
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

fprintf('\n=== MILESTONE M3 metrics [CBF: %s | VisCBF: %d] ===\n', upper(cbf_mode), vis_cbf_enable);
fprintf('KF Position estimation RMS:          %.3f m\n', rms(pos_est_err(idx_post), 'omitnan'));
fprintf('KF Velocity estimation RMS:          %.3f m/s\n', rms(vel_est_err(idx_post), 'omitnan'));
fprintf('Valid camera measurements:           %.1f %%\n', 100 * mean(meas_valid_hist(1:N)));
fprintf('Target visible / occluded time:      %.1f %% / %.1f %%\n', ...
    100 * mean(visible_hist(idx_post)), 100 * mean(occluded_hist(idx_post)));
los_finite = los_clear_hist(idx_post);
los_finite = los_finite(isfinite(los_finite));
if ~isempty(los_finite)
    fprintf('Min LOS cylinder clearance:          %.3f m (< 0 => occluded)\n', min(los_finite));
end
fprintf('Active time Visibility CBF:          %.1f %%\n', 100 * mean(vis_active_hist(idx_post)));
fprintf('Trajectory error RMS:                %.3f m\n', rms(err_follow_hist(idx_post)));
fprintf('Trajectory error Max:                %.3f m\n', max(err_follow_hist(idx_post)));
fprintf('Minimum static obstacle distance:    %.3f m (0 collisions => > 0)\n', min(min_dist_hist(1:N)));
fprintf('Minimum distance from Bill:          %.3f m\n', min(dist_bill_hist(idx_post)));
fprintf('Active time CBF (total):             %.1f %%\n', 100 * mean(cbf_active_hist(1:N)));
fprintf('CBF Commutation (switch):            %d (%.2f switches/s)\n', switches, switches / (N * dt));
fprintf('CBF intervention ||u_safe-u*|| RMS/max: %.3f / %.3f m/s^2\n', ...
    rms(u_diff_hist(1:N)), max(u_diff_hist(1:N)));
fprintf('CBF solve time mean / max:           %.3f / %.3f ms\n', ...
    1e3 * mean(t_cbf_hist(1:N)), 1e3 * max(t_cbf_hist(1:N)));
if strcmpi(cbf_mode, 'qp')
    fprintf('CBF-QP max slack:                    %.4e\n', max(slack_hist(1:N)));
end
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
plot(P_obs_xy(2,:), P_obs_xy(1,:), 'r.', 'MarkerSize', 12);
theta_cyl = linspace(0, 2*pi, 36);
for i = 1:num_obs
    plot(P_obs_xy(2,i) + r_obs_static(i)*cos(theta_cyl), ...
         P_obs_xy(1,i) + r_obs_static(i)*sin(theta_cyl), 'r-', 'LineWidth', 1.5);
end
leg_entries = {'Bill (true)', 'Bill (KF est.)', 'Camera meas.', 'Drone', 'Static cylinders'};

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
title(sprintf('2D Fly map with Cylinders & VisCBF [%s | vis=%d]', upper(cbf_mode), vis_cbf_enable));

%% Save results for comparison (compare_cbf.m)
res.cbf_mode            = lower(cbf_mode);
res.vis_cbf_enable      = vis_cbf_enable;
res.dt                  = dt;
res.t_hist              = t_hist;
res.t_takeoff           = t_takeoff;
res.err_follow_hist     = err_follow_hist(1:N);
res.min_dist_hist       = min_dist_hist(1:N);
res.min_dist_dyn_hist   = min_dist_dyn_hist(1:N);
res.dist_bill_hist      = dist_bill_hist(1:N);
res.cbf_active_hist     = cbf_active_hist(1:N);
res.cbf_dyn_active_hist = cbf_dyn_active_hist(1:N);
res.switches            = switches;
res.psi_err_los_hist    = psi_err_los_hist(1:N);
res.t_cbf_hist          = t_cbf_hist(1:N);
res.u_diff_hist         = u_diff_hist(1:N);
res.slack_hist          = slack_hist(1:N);
res.visible_hist        = visible_hist(1:N);
res.occluded_hist       = occluded_hist(1:N);
res.los_clear_hist      = los_clear_hist(1:N);
res.vis_active_hist     = vis_active_hist(1:N);
res.pos_drone_hist      = pos_drone_hist(:, 1:N);
res.pos_bill_hist       = pos_bill_hist(:, 1:N);
res.pos_dyn_hist        = pos_dyn_hist(:, :, 1:N);
res.P_obs_xy            = P_obs_xy;
res.r_obs_static        = r_obs_static;
res.r_obs_all           = r_obs_all;
res.num_dyn_obs         = num_dyn_obs;

out_file      = sprintf('results_%s.mat', lower(cbf_mode));
out_file_full = sprintf('results_%s_vis%d.mat', lower(cbf_mode), vis_cbf_enable);
save(out_file, 'res');
save(out_file_full, 'res');
fprintf('Risultati salvati in %s e %s\n', out_file, out_file_full);
