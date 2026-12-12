function [u_safe, is_active] = cbf_dynamic_analytical(p, dp, u_star, p_obs, dp_obs, ddp_obs, params, was_active, r_obs)
% CBF dinamica unificata (HOCBF h = |d|^2 + mu*d.dd) con isteresi, raggio per-ostacolo
% e rilevazione automatica online statico/dinamico dalla velocità stimata dell'ostacolo.
if nargin < 5 || isempty(dp_obs), dp_obs = zeros(3, 1); end
if nargin < 6 || isempty(ddp_obs), ddp_obs = zeros(3, 1); end
if nargin < 8 || isempty(was_active), was_active = false; end
if nargin < 9 || isempty(r_obs), r_obs = params.r_person; end

v_obs = norm(dp_obs(1:2));
if isfield(params, 'v_obs_low'),  v_lo = params.v_obs_low;  else, v_lo = 0.05; end
if isfield(params, 'v_obs_high'), v_hi = params.v_obs_high; else, v_hi = 0.50; end
s_raw = max(0, min(1, (v_obs - v_lo) / max(v_hi - v_lo, 1e-3)));
s_dyn = s_raw^2 * (3 - 2 * s_raw);   % 0 = statico, 1 = mobile (transizione C^1 morbida)

if isfield(params, 'mu_static'),       mu_st = params.mu_static;       else, mu_st = params.mu;       end
if isfield(params, 'alpha_static'),    al_st = params.alpha_static;    else, al_st = params.alpha;    end
if isfield(params, 'd_margin_static'), dm_st = params.d_margin_static; else, dm_st = params.d_margin; end

dm_dyn = params.d_margin;
if isfield(params, 'd_margin_dyn')
    dm_dyn = params.d_margin_dyn;
end

mu       = (1 - s_dyn) * mu_st + s_dyn * params.mu;
alpha    = (1 - s_dyn) * al_st + s_dyn * params.alpha;
d_margin = (1 - s_dyn) * dm_st + s_dyn * dm_dyn;
d_min    = params.r_drone + r_obs + d_margin;

delta = d_min^2;
if isfield(params, 'delta1_offset')
    delta1_offset = params.delta1_offset;
else
    delta1_offset = 0.55;
end
delta1 = delta + delta1_offset;

if isfield(params, 'viol_hyst')
    eps_hyst = params.viol_hyst;
else
    eps_hyst = 0.25;
end

d     = p(1:2)  - p_obs(1:2);
dd    = dp(1:2) - dp_obs(1:2);
dist2 = d' * d;

if dist2 < 1e-6
    u_safe = u_star; is_active = false; return;
end

h     = dist2 + mu * (d' * dd);
h_bar = h - delta;

% Vincolo d'u >= b  (da ddot(h) + alpha*dot(h) >= 0)
b = -((2/mu) * (d' * dd) + (dd' * dd) + (alpha/mu) * h_bar) + d' * ddp_obs(1:2);

viol = b - d' * u_star(1:2);

% Isteresi safety-preserving contro il chattering:
% - se era attiva: resta attiva finche viol > 0 oppure (h < delta1 e viol > -eps_hyst)
% - se era spenta: si attiva se viol > eps_hyst oppure (h < delta + 0.5*delta1_offset e viol > 0)
if was_active
    is_active = (viol > 0) || ((h < delta1) && (viol > -eps_hyst));
else
    is_active = (viol > eps_hyst) || ((h < delta + 0.5 * delta1_offset) && (viol > 0));
end

if ~is_active
    u_safe = u_star;
    return;
end

u_safe   = u_star;
viol_pos = max(0, viol);
if viol_pos > 0
    % 1. Correzione minima radiale lungo d
    u_rad = (viol_pos / dist2) * d;

    % 2. Componente tangenziale per aggirare l'ostacolo anziché rimbalzare frontalmente
    dist  = sqrt(dist2);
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
    u_tan     = side * k_swerve * v_closing * (viol_pos / dist) * t_hat;

    u_safe(1:2) = u_star(1:2) + u_rad + u_tan;
end
end
