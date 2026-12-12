function [z_ned, R_meas_ned, meas_valid, status] = simulate_target_sensor( ...
    p_bill_ned, p_drone, R_drone, P_cyl_xy, k, sensor, r_cyl_all, h_cyl_all)
% SIMULATE_TARGET_SENSOR Simulates a noisy 3D onboard RGB-D/camera sensor in NED
% with finite sampling rate, camera FOV/range limits, and 3D cylinder occlusions.

if nargin < 7 || isempty(r_cyl_all)
    r_cyl_all = sensor.obs_occ_radius * ones(1, size(P_cyl_xy, 2));
end
if nargin < 8 || isempty(h_cyl_all)
    h_cyl_all = 4.0 * ones(1, size(P_cyl_xy, 2));
end
if isfield(sensor, 'z_bill_vis'),    z_bill_vis    = sensor.z_bill_vis;           else, z_bill_vis    = 1.0;        end
if isfield(sensor, 'cam_pitch_deg'), cam_pitch_rad = deg2rad(sensor.cam_pitch_deg); else, cam_pitch_rad = deg2rad(20); end

z_ned      = NaN(3, 1);
R_meas_ned = eye(3);
meas_valid = false;

%% 1. Range & Camera FOV check (evaluated at full rate for visibility metrics)
% In NED body frame, CoppeliaSim front optical axis (+X_sim) is +b2 (index 2).
p_bill_torso = [p_bill_ned(1); p_bill_ned(2); -z_bill_vis];
r_body_torso = R_drone' * (p_bill_torso - p_drone);

lat      = r_body_torso(1);
depth    = r_body_torso(2);
vert     = r_body_torso(3);
rng_dist = norm(r_body_torso);

in_range = (rng_dist >= sensor.min_range) && (rng_dist <= sensor.max_range);
ang_h    = abs(atan2(lat, depth));
ang_v    = abs(atan2(vert, depth) - cam_pitch_rad);
in_fov   = (depth > 0.05) && ...
           (ang_h <= deg2rad(sensor.fov_h_deg / 2)) && ...
           (ang_v <= deg2rad(sensor.fov_v_deg / 2));

%% 2. 3D Cylinder Occlusion check along LOS drone <-> Bill
r  = p_drone(1:2) - p_bill_ned(1:2);
r2 = r' * r;
occluded      = false;
min_los_clear = inf;

if r2 > 1e-4
    for i = 1:size(P_cyl_xy, 2)
        o     = P_cyl_xy(:, i) - p_bill_ned(1:2);
        tstar = (r' * o) / r2;
        if tstar > 0.02 && tstar < 0.98
            h_ray = (1 - tstar) * z_bill_vis + tstar * (-p_drone(3));
            if h_ray < h_cyl_all(i)
                los_clear     = norm(tstar * r - o) - r_cyl_all(i);
                min_los_clear = min(min_los_clear, los_clear);
                if los_clear < 0
                    occluded = true;
                end
            end
        end
    end
end

status.in_range      = in_range;
status.in_fov        = in_fov;
status.occluded      = occluded;
status.min_los_clear = min_los_clear;
status.visible       = in_range && in_fov && (~occluded);

%% 3. Sensor sampling rate & occlusion/FOV gating
if mod(k - 1, sensor.sample_every) ~= 0
    return;
end
if sensor.check_occlusion && ~status.visible
    return;
end

%% 4. Anisotropic Gaussian noise in body frame rotated back to NED
r_body  = R_drone' * (p_bill_ned - p_drone);
Sigma_b = diag([sensor.sigma_lat^2, sensor.sigma_depth^2, sensor.sigma_vert^2]);
noise_b = [sensor.sigma_lat; sensor.sigma_depth; sensor.sigma_vert] .* randn(3, 1);

z_body     = r_body + noise_b;
z_ned      = p_drone + R_drone * z_body;
R_meas_ned = R_drone * Sigma_b * R_drone';
meas_valid = true;
end
