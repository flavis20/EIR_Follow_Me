function [u_safe, is_active] = cbf_dynamic_analytical(p, dp, u_star, p_obs, dp_obs, ddp_obs, params, ~)
% CBF dinamica (HOCBF h = |d|^2 + mu*d.dd): proiezione minima di u_star sul vincolo.
if isempty(ddp_obs), ddp_obs = zeros(3,1); end
mu    = params.mu;  alpha = params.alpha;
d_min = params.r_drone + params.r_person + params.d_margin;

d  = p(1:2)  - p_obs(1:2);
dd = dp(1:2) - dp_obs(1:2);
dist2 = d'*d;

if dist2 < 1e-6
    u_safe = u_star;  is_active = false;  return;
end

h_bar = dist2 + mu*(d'*dd) - d_min^2;

% vincolo: d.u >= b
b = -((2/mu)*(d'*dd) + dd'*dd + (alpha/mu)*h_bar - d'*ddp_obs(1:2));

viol = b - d'*u_star(1:2);          % > 0 => u_star viola il vincolo
if viol <= 0
    u_safe = u_star;  is_active = false;
else
    u_safe = u_star;
    u_safe(1:2) = u_star(1:2) + (viol/dist2) * d;   % correzione minima lungo d
    is_active = true;
end
end