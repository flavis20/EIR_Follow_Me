function [u_safe, is_active] = cbf_dynamic_analytical(p, dp, u_star, p_obs, dp_obs, ddp_obs, params, was_active, r_obs)
% CBF_DYNAMIC_ANALYTICAL Closed-form CBF filter for one cylindrical obstacle,
% static or moving (HOCBF h = |d|^2 + mu * d'*dd), with hysteresis.
%
% Static/moving behaviour is blended online from the estimated obstacle speed
% (see blend_obstacle_params). The constraint has the form d' * u >= b, solved
% by a minimal radial correction plus a tangential swerve.

if nargin < 5 || isempty(dp_obs),   dp_obs   = zeros(3, 1); end
if nargin < 6 || isempty(ddp_obs),  ddp_obs  = zeros(3, 1); end
if nargin < 8 || isempty(was_active), was_active = false;   end
if nargin < 9 || isempty(r_obs),    r_obs    = params.r_person; end

%% Parameters blended between static and moving tuning
[mu, alpha, d_margin, ~] = blend_obstacle_params(norm(dp_obs(1:2)), params);
d_min = params.r_drone + r_obs + d_margin;

delta = d_min^2;
if isfield(params, 'delta1_offset'), delta1_offset = params.delta1_offset; else, delta1_offset = 0.55; end
if isfield(params, 'viol_hyst'),     eps_hyst      = params.viol_hyst;     else, eps_hyst      = 0.25; end
delta1 = delta + delta1_offset;   % hysteresis release threshold

%% Barrier and constraint d' * u >= b
d     = p(1:2)  - p_obs(1:2);
dd    = dp(1:2) - dp_obs(1:2);
dist2 = d' * d;

if dist2 < 1e-6
    u_safe = u_star; is_active = false; return;
end

h     = dist2 + mu * (d' * dd);
h_bar = h - delta;

% From  h_ddot + alpha * h_dot >= 0
b = -((2/mu) * (d' * dd) + (dd' * dd) + (alpha/mu) * h_bar) + d' * ddp_obs(1:2);

viol = b - d' * u_star(1:2);   % > 0 means u_star violates the constraint

%% Safety-preserving hysteresis against chattering
%  - was on : stay on while viol > 0, or (h < delta1 and viol > -eps_hyst)
%  - was off: turn on if viol > eps_hyst, or (h < delta + 0.5*offset and viol > 0)
if was_active
    is_active = (viol > 0) || ((h < delta1) && (viol > -eps_hyst));
else
    is_active = (viol > eps_hyst) || ((h < delta + 0.5 * delta1_offset) && (viol > 0));
end

u_safe = u_star;
if ~is_active
    return;
end

%% Correction
viol_pos = max(0, viol);
if viol_pos > 0
    % 1. Minimal radial correction along d
    u_rad = (viol_pos / dist2) * d;

    % 2. Tangential component: go around the obstacle instead of bouncing back
    dist  = sqrt(dist2);
    n_hat = d / dist;
    t_hat = [-n_hat(2); n_hat(1)];   % unit vector orthogonal to d (left)

    % Pick the side consistent with u_star / relative velocity
    side_score = t_hat' * (u_star(1:2) + 0.5 * dd);
    side = 1.0;
    if side_score < 0
        side = -1.0;
    end

    % Swerve only while closing in head-on (n_hat' * dd < 0)
    v_closing = max(0, -(n_hat' * dd));
    k_swerve  = 0.35;   % swerve intensity
    u_tan     = side * k_swerve * v_closing * (viol_pos / dist) * t_hat;

    u_safe(1:2) = u_star(1:2) + u_rad + u_tan;
end
end
