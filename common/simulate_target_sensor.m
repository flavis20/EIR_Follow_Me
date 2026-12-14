function [z_ned, R_meas_ned, meas_valid, status] = simulate_target_sensor( ...
    p_bill_ned, p_drone, R_drone, P_cyl_xy, k, sensor, r_cyl_all, h_cyl_all)
% SIMULATE_TARGET_SENSOR Simulates a noisy onboard RGB-D camera in NED, with
% finite sampling rate, range/FOV limits and occlusions from vertical cylinders.
%
% Inputs:
%   p_bill_ned, p_drone, R_drone : true target position, drone position and attitude
%   P_cyl_xy                     : 2xM cylinder centres (NED, XY)
%   k                            : control step index (used for the sampling rate)
%   sensor                       : sensor parameters (FOV, range, noise, ...)
%   r_cyl_all, h_cyl_all         : 1xM cylinder radii and heights (optional)
% Outputs:
%   z_ned, R_meas_ned : noisy position measurement and its covariance (NED)
%   meas_valid        : true if a measurement is delivered at this step
%   status            : visibility diagnostics (in_range, in_fov, occluded, ...)

% Defaults for optional inputs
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

%% 1. Range and FOV check (evaluated at every step, for the visibility metrics)
% The camera looks along the body +b2 axis (CoppeliaSim +X), pitched down by cam_pitch.
% The target is aimed at its torso centre, not at the ground position.
p_bill_torso = [p_bill_ned(1); p_bill_ned(2); -z_bill_vis];
r_body_torso = R_drone' * (p_bill_torso - p_drone);

lat      = r_body_torso(1);   % lateral (right)
depth    = r_body_torso(2);   % along the optical axis
vert     = r_body_torso(3);   % vertical (down)
rng_dist = norm(r_body_torso);

in_range = (rng_dist >= sensor.min_range) && (rng_dist <= sensor.max_range);
ang_h    = abs(atan2(lat, depth));
ang_v    = abs(atan2(vert, depth) - cam_pitch_rad);
in_fov   = (depth > 0.05) && ...
           (ang_h <= deg2rad(sensor.fov_h_deg / 2)) && ...
           (ang_v <= deg2rad(sensor.fov_v_deg / 2));

%% 2. Occlusion check: does a cylinder block the line of sight drone <-> target?
% r points from the target to the drone; tstar in (0,1) is the position along it
% of the point closest to each cylinder centre.
r  = p_drone(1:2) - p_bill_ned(1:2);
r2 = r' * r;
occluded      = false;
min_los_clear = inf;

if r2 > 1e-4
    for i = 1:size(P_cyl_xy, 2)
        o     = P_cyl_xy(:, i) - p_bill_ned(1:2);
        tstar = (r' * o) / r2;
        if tstar > 0.02 && tstar < 0.98
            % The ray only matters if it passes below the cylinder top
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

%% 3. Sampling rate and visibility gating
if mod(k - 1, sensor.sample_every) ~= 0
    return;   % no new frame at this step
end
if sensor.check_occlusion && ~status.visible
    return;   % target not visible: measurement dropout
end

%% 4. Anisotropic Gaussian noise in the body frame, rotated back to NED
r_body  = R_drone' * (p_bill_ned - p_drone);
Sigma_b = diag([sensor.sigma_lat^2, sensor.sigma_depth^2, sensor.sigma_vert^2]);
noise_b = [sensor.sigma_lat; sensor.sigma_depth; sensor.sigma_vert] .* randn(3, 1);

z_body     = r_body + noise_b;
z_ned      = p_drone + R_drone * z_body;
R_meas_ned = R_drone * Sigma_b * R_drone';
meas_valid = true;
end
