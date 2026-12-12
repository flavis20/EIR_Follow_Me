function [u_safe, active_vec, slack_val, is_vis_active] = cbf_qp( ...
    p, dp, u_star, P_obs_all, dP_obs_all, ddP_obs_all, r_obs_all, params, a_max, A_vis, b_vis)
% CBF_QP Multi-obstacle Collision + Visibility Control Barrier Function via QP.
% at each step solve using [u_x; u_y; delta_coll; delta_vis]:
%   min  0.5*||u_xy - u_star_xy||^2 + 0.5*p_slack*delta_coll^2 + 0.5*p_slack_vis*delta_vis^2
%   s.t.  d_i' * u_xy + delta_coll >= b_i          (collision hard, i = 1..M)
%         A_vis(m,:) * u_xy + delta_vis >= b_vis(m) (visibility soft, m = 1..K)
%         -a_max <= u_x, u_y <= a_max,  delta_coll >= 0,  delta_vis >= 0

if nargin < 9 || isempty(a_max),  a_max = 4.5; end
if nargin < 10 || isempty(A_vis), A_vis = zeros(0, 2); b_vis = zeros(0, 1); end
if isfield(params, 'p_slack'),     p_slack     = params.p_slack;     else, p_slack     = 1e4; end
if isfield(params, 'p_slack_vis'), p_slack_vis = params.p_slack_vis; else, p_slack_vis = 25; end
if isfield(params, 'v_obs_low'),   v_lo        = params.v_obs_low;   else, v_lo        = 0.05; end
if isfield(params, 'v_obs_high'),  v_hi        = params.v_obs_high;  else, v_hi        = 0.50; end
if isfield(params, 'mu_static'),       mu_st = params.mu_static;       else, mu_st = params.mu;       end
if isfield(params, 'alpha_static'),    al_st = params.alpha_static;    else, al_st = params.alpha;    end
if isfield(params, 'd_margin_static'), dm_st = params.d_margin_static; else, dm_st = params.d_margin; end
if isfield(params, 'd_margin_dyn'),    dm_dy = params.d_margin_dyn;    else, dm_dy = params.d_margin; end

M             = size(P_obs_all, 2);
n_vis         = size(A_vis, 1);
u_safe        = u_star;
active_vec    = false(1, M);
slack_val     = 0;
is_vis_active = false;

%collision constraints A_coll * [u_x; u_y; delta_coll; delta_vis] <= b_coll
A_coll    = zeros(M, 4);
b_coll    = zeros(M, 1);
valid_idx = zeros(1, M);
n_coll    = 0;

for i = 1:M
    d     = p(1:2)  - P_obs_all(1:2, i);
    dd    = dp(1:2) - dP_obs_all(1:2, i);
    dist2 = d' * d;

    if dist2 < 1e-6
        continue;
    end

    v_obs = norm(dP_obs_all(1:2, i));
    s_raw = max(0, min(1, (v_obs - v_lo) / max(v_hi - v_lo, 1e-3)));
    s_dyn = s_raw^2 * (3 - 2 * s_raw);

    mu       = (1 - s_dyn) * mu_st + s_dyn * params.mu;
    alpha    = (1 - s_dyn) * al_st + s_dyn * params.alpha;
    d_margin = (1 - s_dyn) * dm_st + s_dyn * dm_dy;
    d_min    = params.r_drone + r_obs_all(i) + d_margin;

    h_bar = dist2 + mu * (d' * dd) - d_min^2;
    b_i   = -((2 / mu) * (d' * dd) + (dd' * dd) + (alpha / mu) * h_bar) + d' * ddP_obs_all(1:2, i);

    n_coll            = n_coll + 1;
    A_coll(n_coll, :) = [-d(1), -d(2), -1.0, 0.0];
    b_coll(n_coll)    = -b_i;
    valid_idx(n_coll) = i;
end

if n_coll == 0 && n_vis == 0
    return;
end

A_coll    = A_coll(1:n_coll, :);
b_coll    = b_coll(1:n_coll);
valid_idx = valid_idx(1:n_coll);

if n_vis > 0
    A_vis_qp = [-A_vis(:, 1), -A_vis(:, 2), zeros(n_vis, 1), -ones(n_vis, 1)];
    b_vis_qp = -b_vis(:);
else
    A_vis_qp = zeros(0, 4);
    b_vis_qp = zeros(0, 1);
end

A      = [A_coll; A_vis_qp];
b_ineq = [b_coll; b_vis_qp];

% QP problem: 0.5 * z' * H * z + f' * z
H  = diag([1.0, 1.0, p_slack, p_slack_vis]);
f  = [-u_star(1); -u_star(2); 0.0; 0.0];
lb = [-a_max; -a_max; 0.0; 0.0];
ub = [ a_max;  a_max; inf; inf];

persistent has_quadprog qp_opts warned_fallback;
if isempty(has_quadprog)
    has_quadprog = (exist('quadprog', 'file') == 2);
    if has_quadprog
        try
            qp_opts = optimoptions('quadprog', 'Display', 'off', 'Algorithm', 'interior-point-convex');
        catch
            qp_opts = optimoptions('quadprog', 'Display', 'off');
        end
    end
end

if has_quadprog
    [z_opt, ~, exitflag, ~, lambda] = quadprog(H, f, A, b_ineq, [], [], lb, ub, [], qp_opts);
    if exitflag > 0 && ~isempty(z_opt)
        u_safe(1:2)           = z_opt(1:2);
        slack_val             = max(0, z_opt(3));
        active_vec(valid_idx) = (lambda.ineqlin(1:n_coll) > 1e-5)';
        is_vis_active         = any(lambda.ineqlin(n_coll+1:end) > 1e-5);
    else
        [z_opt, lam] = solve_qp_dual(H, f, A, b_ineq, lb, ub);
        u_safe(1:2)           = z_opt(1:2);
        slack_val             = max(0, z_opt(3));
        active_vec(valid_idx) = (lam(1:n_coll) > 1e-5)';
        is_vis_active         = any(lam(n_coll+1:end) > 1e-5);
    end
else
    if isempty(warned_fallback)
        warning('quadprog non trovato (Optimization Toolbox assente): uso risolutore duale interno.');
        warned_fallback = true;
    end
    [z_opt, lam] = solve_qp_dual(H, f, A, b_ineq, lb, ub);
    u_safe(1:2)           = z_opt(1:2);
    slack_val             = max(0, z_opt(3));
    active_vec(valid_idx) = (lam(1:n_coll) > 1e-5)';
    is_vis_active         = any(lam(n_coll+1:end) > 1e-5);
end
end

function [z, lam] = solve_qp_dual(H, f, A, b_ineq, lb, ub)
% dual projected resolver for convess QP  with diagonal H.
H_inv = diag(1 ./ diag(H));
L     = norm(A * H_inv * A', 2) + 1e-9;
step  = 1.0 / L;

lam = zeros(size(A, 1), 1);
for iter = 1:120
    z    = min(ub, max(lb, -H_inv * (f + A' * lam)));
    grad = A * z - b_ineq;
    lam  = max(0, lam + step * grad);
end
z = min(ub, max(lb, -H_inv * (f + A' * lam)));
end
