function s = quintic_blend(u)
% QUINTIC_BLEND C^2 smoothstep: 0 for u <= 0, 1 for u >= 1, quintic in between.
% First and second derivatives vanish at both ends (no jumps in v and a).
u = max(0, min(1, u));
s = u^3 * (10 - 15 * u + 6 * u^2);
end
