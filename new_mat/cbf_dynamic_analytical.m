function [u_safe, is_active] = cbf_dynamic_analytical(p, dp, u_star, p_obs, dp_obs, ddp_obs, params, ~)
% CBF dinamica (HOCBF h = |d|^2 + mu*d.dd): proiezione minima + aggiramento tangenziale.
if isempty(ddp_obs), ddp_obs = zeros(3,1); end
mu    = params.mu;
alpha = params.alpha;
d_margin = params.d_margin;
if isfield(params, 'd_margin_dyn')
    d_margin = params.d_margin_dyn;
end
d_min = params.r_drone + params.r_person + d_margin;

d  = p(1:2)  - p_obs(1:2);
dd = dp(1:2) - dp_obs(1:2);
dist2 = d' * d;

if dist2 < 1e-6
    u_safe = u_star; is_active = false; return;
end

h_bar = dist2 + mu * (d' * dd) - d_min^2;

% Vincolo d'u >= b  (da ddot(h) + alpha*dot(h) >= 0)
b = -((2/mu) * (d' * dd) + (dd' * dd) + (alpha/mu) * h_bar) + d' * ddp_obs(1:2);

viol = b - d' * u_star(1:2);
if viol <= 0
    u_safe = u_star;
    is_active = false;
else
    u_safe = u_star;
    % 1. Correzione minima radiale lungo d
    u_rad = (viol / dist2) * d;

    % 2. Componente tangenziale per aggirare l'ostacolo anziché rimbalzare frontalmente
    dist = sqrt(dist2);
    n_hat = d / dist;
    t_hat = [-n_hat(2); n_hat(1)]; % versore ortogonale a d (sinistra)

    % Sceglie il lato di aggiramento coerente con u_star o con la velocità relativa
    side_score = t_hat' * (u_star(1:2) + 0.5 * dd);
    side = 1.0;
    if side_score < 0
        side = -1.0;
    end

    % Attiva l'aggiramento solo quando c'è avvicinamento frontale (d' * dd < 0)
    v_closing = max(0, -(n_hat' * dd));
    k_swerve  = 0.35; % intensità aggiramento laterale
    u_tan     = side * k_swerve * v_closing * (viol / dist) * t_hat;

    u_safe(1:2) = u_star(1:2) + u_rad + u_tan;
    is_active = true;
end
end