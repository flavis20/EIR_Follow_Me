function [mu, alpha, d_margin, s_dyn] = blend_obstacle_params(v_obs, params)
% BLEND_OBSTACLE_PARAMS Smoothly interpolates CBF parameters between the
% "static" and "moving" tunings, based on the estimated obstacle speed.
%   s_dyn = 0 -> static obstacle, s_dyn = 1 -> fully dynamic (C^1 transition
%   between params.v_obs_low and params.v_obs_high).
if isfield(params, 'v_obs_low'),  v_lo = params.v_obs_low;  else, v_lo = 0.05; end
if isfield(params, 'v_obs_high'), v_hi = params.v_obs_high; else, v_hi = 0.50; end
if isfield(params, 'mu_static'),       mu_st = params.mu_static;       else, mu_st = params.mu;       end
if isfield(params, 'alpha_static'),    al_st = params.alpha_static;    else, al_st = params.alpha;    end
if isfield(params, 'd_margin_static'), dm_st = params.d_margin_static; else, dm_st = params.d_margin; end
if isfield(params, 'd_margin_dyn'),    dm_dy = params.d_margin_dyn;    else, dm_dy = params.d_margin; end

s_raw = max(0, min(1, (v_obs - v_lo) / max(v_hi - v_lo, 1e-3)));
s_dyn = s_raw^2 * (3 - 2 * s_raw);

mu       = (1 - s_dyn) * mu_st + s_dyn * params.mu;
alpha    = (1 - s_dyn) * al_st + s_dyn * params.alpha;
d_margin = (1 - s_dyn) * dm_st + s_dyn * dm_dy;
end
