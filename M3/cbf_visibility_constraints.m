function [A_vis, b_vis, vis_idx, h_vis_min] = cbf_visibility_constraints( ...
    p, dp, p_bill, dp_bill, P_obs_all, dP_obs_all, ddP_obs_all, r_cyl_all, h_cyl_all, params, u_hint)
% CBF_VISIBILITY_CONSTRAINTS Builds linear constraints A_vis * u_xy >= b_vis that
% keep the line of sight (LOS) drone -> target free from cylindrical occluders.
%
% Barrier of relative degree 2, for each cylinder that could block the LOS:
%   g_vis = ||p_perp||^2 - (r_cyl + margin_vis)^2 >= 0
%   h_vis = g_vis + mu_vis * dg_vis
%   dh_vis + alpha_vis * h_vis >= 0   ==>   a_v' * u_xy >= b_v
% where p_perp is the vector from the cylinder centre to the closest point on the LOS.
%
% Inputs: drone and target state, obstacle states (position, velocity, acceleration),
%         cylinder radii/heights, parameters, optional acceleration hint u_hint.
% Outputs: A_vis, b_vis (one row per relevant cylinder), vis_idx (cylinder indices),
%          h_vis_min (smallest barrier value among them).

if nargin < 11 || isempty(u_hint), u_hint = zeros(2, 1); end
if isfield(params, 'mu_vis'),     mu_v       = params.mu_vis;     else, mu_v       = 0.65; end
if isfield(params, 'alpha_vis'),  al_v       = params.alpha_vis;  else, al_v       = 1.5;  end
if isfield(params, 'margin_vis'), m_vis      = params.margin_vis; else, m_vis      = 0.15; end
if isfield(params, 'z_bill_vis'), z_bill_vis = params.z_bill_vis; else, z_bill_vis = 1.0;  end

M         = size(P_obs_all, 2);
A_vis     = zeros(0, 2);
b_vis     = zeros(0, 1);
vis_idx   = zeros(1, 0);
h_vis_min = inf;

% r: target -> drone vector (XY); drone too close to the target means no occlusion
r  = p(1:2) - p_bill(1:2);
r2 = r' * r;
if r2 < 0.25^2 || M == 0
    return;
end

dr = dp(1:2) - dp_bill(1:2);

for i = 1:M
    o     = P_obs_all(1:2, i) - p_bill(1:2);
    tstar = (r' * o) / r2;   % position of the closest LOS point (0 = target, 1 = drone)

    % A cylinder can only occlude if it lies strictly between target and drone
    if tstar <= 0.05 || tstar >= 0.98
        continue;
    end
    if norm(o) <= r_cyl_all(i) + 0.05   % target is (almost) inside the cylinder
        continue;
    end

    % 3D check: does the LOS pass above the cylinder (e.g. a low bench)?
    h_ray = (1 - tstar) * z_bill_vis + tstar * (-p(3));
    if h_ray >= h_cyl_all(i)
        continue;
    end

    R_occ  = r_cyl_all(i) + m_vis;
    p_perp = tstar * r - o;
    d_perp = norm(p_perp);
    if d_perp > R_occ + 0.55   % far from the LOS: constraint not needed yet
        continue;
    end

    % Time derivatives of the LOS geometry
    do      = dP_obs_all(1:2, i) - dp_bill(1:2);
    dtstar  = (dr' * o + r' * do - 2 * tstar * (r' * dr)) / r2;
    dp_perp = dtstar * r + tstar * dr - do;

    g_vis  = d_perp^2 - R_occ^2;
    dg_vis = 2 * (p_perp' * (tstar * dr - do));
    h_vis  = g_vis + mu_v * dg_vis;

    % Symmetry breaking: drone aligned exactly behind the cylinder centre,
    % so pick a sideways direction following the current motion
    p_eff = p_perp;
    if d_perp < 0.05
        t_hat = [-r(2); r(1)] / sqrt(r2);
        if t_hat' * (u_hint(1:2) + 0.5 * dp(1:2)) < 0
            t_hat = -t_hat;
        end
        p_eff = 0.05 * t_hat;
    end

    % Constraint a_v' * u >= b_v
    a_v = 2 * tstar * p_eff;
    c_v = 2 * (dp_perp' * (tstar * dr - do)) + 2 * (p_perp' * (dtstar * dr - ddP_obs_all(1:2, i)));
    b_v = -((1 / mu_v) * dg_vis + c_v + (al_v / mu_v) * h_vis);

    % Normalize so that ||a_v|| <= 1 (keeps the QP slack penalty well scaled)
    scale = max(norm(a_v), 0.25);
    a_v   = a_v / scale;
    b_v   = b_v / scale;

    A_vis(end+1, :) = a_v'; %#ok<AGROW>
    b_vis(end+1, 1) = b_v;  %#ok<AGROW>
    vis_idx(end+1)  = i;    %#ok<AGROW>
    h_vis_min       = min(h_vis_min, h_vis);
end
end
