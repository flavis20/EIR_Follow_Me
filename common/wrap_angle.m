function a = wrap_angle(a)
% WRAP_ANGLE Wraps an angle (or array of angles) to [-pi, pi].
a = atan2(sin(a), cos(a));
end
