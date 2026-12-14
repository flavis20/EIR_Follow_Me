function wake_xy = wake_target_xy(trail_p, trail_s, n_tr, dist_behind, offsets, weights)
% WAKE_TARGET_XY Smooth XY target on the target's trail, 'dist_behind' metres
% behind its current position (measured along the arc length).
%
% The trail is sampled at several arc-length offsets around the nominal point
% and averaged with a weighted kernel. Using samples ahead of the nominal point
% lets the reference anticipate turns and round corners.
%   trail_p : 2xN trail points,  trail_s : 1xN cumulative arc length
%   n_tr    : number of valid trail samples
s_d     = trail_s(n_tr) - dist_behind;
wake_xy = [0; 0];
for m = 1:length(offsets)
    s_q = max(0, min(trail_s(n_tr), s_d + offsets(m)));
    j   = find(trail_s(1:n_tr) >= s_q, 1);
    if isempty(j) || j == 1
        pt_q = trail_p(:, 1);
    else
        % linear interpolation between trail points j-1 and j
        lam  = (s_q - trail_s(j-1)) / max(trail_s(j) - trail_s(j-1), 1e-9);
        pt_q = trail_p(:, j-1) + lam * (trail_p(:, j) - trail_p(:, j-1));
    end
    wake_xy = wake_xy + weights(m) * pt_q;
end
end
