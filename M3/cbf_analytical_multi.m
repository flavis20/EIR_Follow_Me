function [u_safe, new_states, is_vis_active] = cbf_analytical_multi( ...
    p, dp, u_star, A_vis, b_vis, P_all, dP_all, ddP_all, r_all, params, cbf_states, a_vis_max)
% CBF_ANALYTICAL_MULTI Analytical (closed-form) safety filter for many obstacles.
%
% Order of operations:
%   1. Visibility CBF (soft): each LOS constraint A_vis*u >= b_vis is applied as a
%      penalized correction, capped at a_vis_max.
%   2. Collision CBF (hard): obstacles are processed from the most to the least
%      critical (lowest h_bar first), with two passes because a later correction
%      can perturb an earlier one.
%
% cbf_states : 1xM hysteresis memory from the previous step
% new_states : 1xM updated activation flags

M = size(P_all, 2);

%% 1. Visibility CBF (soft)
u_pre         = u_star;
is_vis_active = false;
for m = 1:size(A_vis, 1)
    av     = A_vis(m, :)';
    viol_v = b_vis(m) - av' * u_pre(1:2);
    if viol_v > 0
        u_v = (viol_v / (av' * av + 1 / params.p_slack_vis)) * av;
        u_v = saturate_norm(u_v, a_vis_max);
        u_pre(1:2)    = u_pre(1:2) + u_v;
        is_vis_active = true;
    end
end

%% 2. Rank obstacles by criticality (h_bar, ascending)
h_bar_all = zeros(1, M);
for i = 1:M
    di  = p(1:2)  - P_all(1:2, i);
    ddi = dp(1:2) - dP_all(1:2, i);
    [mu_i, ~, dm_i, ~] = blend_obstacle_params(norm(dP_all(1:2, i)), params);
    d_min_i      = params.r_drone + r_all(i) + dm_i;
    h_bar_all(i) = (di' * di) + mu_i * (di' * ddi) - d_min_i^2;
end
[~, order] = sort(h_bar_all);

%% 3. Collision CBF (hard), applied sequentially
u_safe     = u_pre;
new_states = false(1, M);
for rep = 1:2
    for j = order
        was_j = cbf_states(j) || new_states(j);
        [u_safe, a_j] = cbf_dynamic_analytical(p, dp, u_safe, ...
            P_all(:, j), dP_all(:, j), ddP_all(:, j), params, was_j, r_all(j));
        new_states(j) = new_states(j) || a_j;
    end
end
end
