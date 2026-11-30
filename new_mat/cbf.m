function [u_safe, is_active] = cbf(p, dp, u_star, p_obs, params)
% CBF_STATIC_ANALYTICAL Legge di sicurezza in forma chiusa (Cristofaro et al., CDC 2022)
% p, dp   : posizione e velocità del drone 3x1 in NED
% u_star  : accelerazione nominale 3x1 in NED
% p_obs   : posizione dell'ostacolo 3x1 in NED
% params  : struct con mu, r_drone, d_margin, delta1_offset

d_min  = params.r_drone + params.d_margin;
delta  = d_min^2;
delta1 = delta + params.delta1_offset;

diff  = p - p_obs;
dist2 = diff' * diff;

if dist2 < 1e-6
    u_safe    = u_star;
    is_active = 0;
    return;
end

% Funzione barriera del 1° ordine: h(p, dp) = ||p - p_obs||^2 + mu*(p - p_obs)'*dp
h = dist2 + params.mu * (diff' * dp);

% Condizione di attivazione (regione D_delta1 vs D_perp)
in_D_delta1 = (h >= delta1);
in_Du_star  = (2 * (diff' * dp) + params.mu * (dp' * dp) + params.mu * (diff' * u_star) >= -(2 / params.mu) * (h - delta));

if in_D_delta1 || in_Du_star
    u_safe    = u_star;
    is_active = 0;
else
    Pi_parallel = (diff * diff') / dist2;
    Pi_perp     = eye(3) - Pi_parallel;

    u_tan = Pi_perp * u_star;

    % Symmetry-breaking orizzontale se il drone punta frontalmente contro l'ostacolo
    if norm(u_tan) < 0.3 * norm(u_star)
        t_dir = [-diff(2); diff(1); 0];
        if norm(t_dir) > 1e-4
            t_dir = t_dir / norm(t_dir);
            if dot(t_dir, dp) < 0
                t_dir = -t_dir;
            end
            u_tan = u_tan + 1.2 * t_dir;
        end
    end

    u_safe    = -(2 / params.mu) * Pi_parallel * dp + u_tan;
    is_active = 1;
end
end