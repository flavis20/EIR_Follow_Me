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

%% drone parameters
quad.m        = 0.52;
quad.g        = 9.81;
quad.J        = diag([0.0025, 0.0025, 0.0045]);
quad.T_max    = 2.0 * quad.m * quad.g;
quad.max_tilt = deg2rad(30);           % physical tilt cap [rad]

% attitude gains [roll; pitch; yaw] (stable at dt = 50 ms)
quad.kR     = [0.15; 0.15; 0.25];
quad.kOmega = [0.08; 0.08; 0.10];

% outer-loop PD gains + nominal acceleration saturation
Kp       = 2.2;
Kd       = 3.0;
a_xy_max = 3.0;    % [m/s^2] horizontal saturation of u_star
a_z_max  = 3.0;    % [m/s^2] vertical saturation of u_star

%% CBF parameters (UNCHANGED)
cbf_params.mu            = 0.48;
cbf_params.alpha         = 1.5;    % smooth damping near obstacle
cbf_params.r_drone       = 0.45;
cbf_params.d_margin      = 0.35;   % safety margin
cbf_params.delta1_offset = 0.55;   % hysteresis range

%% following & smooth cornering parameters
dist_behind  = 1.7;    % arc-length distance behind Bill along his wake [m]
height_des   = 1.5;    % target flight height [m]
t_takeoff    = 3.0;    % vertical take-off duration [s]
t_blend      = 3.5;    % C^2 horizontal blend onto Bill's wake [s]
wn_ref       = 2.4;    % 2nd-order C^2 reference filter natural freq [rad/s]
v_ref_max    = 1.5;    % max reference speed [m/s]
a_ref_max    = 2.2;    % max reference acceleration [m/s^2]

% 7-point triangular kernel along [s_d - 1.2, s_d + 1.2] m of Bill's wake:
% uses the already-walked future wake ahead of s_d to anticipate & round turns
wake_offsets = linspace(-1.2, 1.2, 7);
wake_weights = [1, 2, 3, 4, 3, 2, 1];
wake_weights = wake_weights / sum(wake_weights);

cam_offset   = -pi/2;  % -pi/2 -> CoppeliaSim body +X (front) points at Bill
yaw_rate_max = 1.5;    % max yaw reference rate [rad/s]
k_psi_ref    = 2.0;    % yaw reference tracking gain [1/s]

%% start simulation
sim.startSimulation();
dt = sim.getSimulationTimeStep();
N  = round(45.0 / dt);

% metrics
t_hist           = (0:N-1) * dt;
err_follow_hist  = zeros(1, N);
min_dist_hist    = zeros(1, N);
dist_bill_hist   = zeros(1, N);
cbf_active_hist  = zeros(1, N);
pos_drone_hist   = zeros(3, N);
pos_bill_hist    = zeros(3, N);
e_psi_hist       = zeros(1, N);
psi_err_los_hist = zeros(1, N);

% static obstacles (read once in 2D)
P_obs_xy = zeros(2, num_obs);
for i = 1:num_obs
    p_obs_sim = cell2mat(sim.getObjectPosition(obs_handles(i), -1))';
    [p_obs_i, ~, ~, ~] = sim2ned(p_obs_sim, zeros(3,1), eye(3), zeros(3,1));
    P_obs_xy(:, i) = p_obs_i(1:2);
end

% initial drone & Bill positions
p_init = cell2mat(sim.getObjectPosition(drone_h, -1))';
[p0, ~, ~, ~] = sim2ned(p_init, zeros(3,1), eye(3), zeros(3,1));

p_bill_init = cell2mat(sim.getObjectPosition(bill_h, -1))';
[p_bill_prev, ~, ~, ~] = sim2ned(p_bill_init, zeros(3,1), eye(3), zeros(3,1));
dp_bill_filt = zeros(3, 1);

% Bill trail parametrised by curvilinear abscissa s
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
cbf_state = false;   % hysteresis memory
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

    %% 2. Bill state + curvilinear trail update
    p_bill_sim = cell2mat(sim.getObjectPosition(bill_h, -1))';
    [p_bill_ned, ~, ~, ~] = sim2ned(p_bill_sim, zeros(3,1), eye(3), zeros(3,1));

    dp_bill_raw  = (p_bill_ned - p_bill_prev) / dt;
    dp_bill_filt = 0.85 * dp_bill_filt + 0.15 * dp_bill_raw;
    p_bill_prev  = p_bill_ned;

    d_new = norm(p_bill_ned(1:2) - trail_p(:, n_tr));
    if d_new > 0.02
        n_tr = n_tr + 1;
        trail_p(:, n_tr) = p_bill_ned(1:2);
        trail_s(n_tr)    = trail_s(n_tr - 1) + d_new;
    end

    %% 3. Obstacles at current drone altitude
    P_obs_ned = [P_obs_xy; p(3) * ones(1, num_obs)];
    dists_2d  = vecnorm(P_obs_xy - p(1:2), 2, 1);

    %% 4. Smooth wake target (lookahead fillet + C^2 blend + 2nd-order filter)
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

    % C^2 quintic blend from initial position p0 onto the wake (no step jump at t=3s)
    u_xy      = max(0, min(1, (t - 0.5) / t_blend));
    sig_xy    = u_xy^3 * (10 - 15 * u_xy + 6 * u_xy^2);
    target_xy = (1 - sig_xy) * p0(1:2) + sig_xy * wake_xy;

    u_z    = max(0, min(1, t / t_takeoff));
    sig_z  = u_z^3 * (10 - 15 * u_z + 6 * u_z^2);
    z_des  = (1 - sig_z) * p0(3) + sig_z * (-height_des);
    target = [target_xy; z_des];

    % Critically-damped 2nd-order filter -> smooth p_d, dp_d AND centripetal ddp_d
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
    ddp_d = a_ref;   % centripetal + tangential acceleration feedforward

    %% 5. Yaw reference: Line-of-Sight (LOS) to Bill + analytic rate feedforward
    r_los    = p_bill_ned(1:2) - p(1:2);
    v_rel    = dp_bill_filt(1:2) - dp(1:2);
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
    psi_err_los_hist(k) = atan2(sin(psi_los - psi_meas), cos(psi_los - psi_meas));

    %% 6. Nominal PD controller + CBF safety filter (UNCHANGED)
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

    if -p(3) < 0.15 && t > t_takeoff
        fprintf('Drone below 0.15 m at t = %.2f s -> stop\n', t);
        N = k; break;
    end
end

sim.stopSimulation();

%% Report and plots
t_hist   = t_hist(1:N);
idx_post = max(1, round(t_takeoff / dt)):N;
fprintf('\n=== MILESTONE M1 metrics ===\n');
fprintf('Trajectory error RMS:                %.3f m\n', rms(err_follow_hist(idx_post)));
fprintf('Trajectory error Max:                %.3f m\n', max(err_follow_hist(idx_post)));
fprintf('Minimum obstacle distance:           %.3f m (0 collisions => > 0)\n', min(min_dist_hist(1:N)));
fprintf('Minimum distance from Bill:          %.3f m\n', min(dist_bill_hist(idx_post)));
fprintf('Active time CBF:                     %.1f %%\n', 100 * mean(cbf_active_hist(1:N)));
fprintf('CBF Commutation (switch):            %d (%.2f switches/s)\n', switches, switches / (N * dt));
fprintf('Yaw tracking error max (psi-psi_d):  %.1f deg\n', rad2deg(max(abs(e_psi_hist(idx_post)))));
fprintf('Pointing error to Bill RMS / max:    %.1f / %.1f deg\n', ...
    rad2deg(rms(psi_err_los_hist(idx_post))), rad2deg(max(abs(psi_err_los_hist(idx_post)))));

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
axis equal; grid on; xlabel('Est [m]'); ylabel('Nord [m]');
legend('Bill trajectory', 'Drone trajectory', 'Obstacles');
title('2D Fly map');