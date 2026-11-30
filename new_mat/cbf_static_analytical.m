function [u_safe, is_active] = cbf_static_analytical(p, dp, u_star, p_obs, params, was_active)
% CBF_STATIC_ANALYTICAL Legge CBF in forma chiusa con isteresi e smorzamento -alpha*h_bar

d_min  = params.r_drone + params.d_margin;
delta  = d_min^2;
delta1 = delta + params.delta1_offset;

diff  = p - p_obs;
dist2 = diff' * diff;

if dist2 < 1e-6
    u_safe    = u_star;
    is_active = false;
    return;
end

% Funzione barriera h e margine h_bar = h - delta
h     = dist2 + params.mu * (diff' * dp);
h_bar = h - delta;

% Condizione di allontanamento naturale con u_star (includendo -alpha * h_bar)
h_dot_nom = 2 * (diff' * dp) + params.mu * (dp' * dp) + params.mu * (diff' * u_star);
in_Du_star = (h_dot_nom >= -params.alpha * h_bar);

% Logica di ISTERESI:
% - Se era spenta: si accende solo se h < delta + 0.5*delta1_offset E u_star non allontana
% - Se era accesa: resta accesa finché h < delta1 E u_star non allontana
if was_active
    need_cbf = (h < delta1) && (~in_Du_star);
else
    need_cbf = (h < delta + 0.5 * params.delta1_offset) && (~in_Du_star);
end

if ~need_cbf
    u_safe    = u_star;
    is_active = false;
else
    Pi_parallel = (diff * diff') / dist2;
    Pi_perp     = eye(3) - Pi_parallel;

    u_tan = Pi_perp * u_star;

    % Symmetry-breaking fluido nel piano orizzontale
    if norm(u_tan) < 0.35 * norm(u_star)
        t_dir = [-diff(2); diff(1); 0];
        if norm(t_dir) > 1e-4
            t_dir = t_dir / norm(t_dir);
            if dot(t_dir, dp) < 0
                t_dir = -t_dir;
            end
            u_tan = u_tan + 1.0 * t_dir;
        end
    end

    % Legge chiusa con termine di classe K (-alpha * h_bar): evita frenate brusche
    u_rad  = -((2 / params.mu) * (diff' * dp) + (dp' * dp) + (params.alpha / params.mu) * h_bar) * (diff / dist2);
    u_safe = u_rad + u_tan;
    is_active = true;
end
end