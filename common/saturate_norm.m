function v = saturate_norm(v, v_max)
% SATURATE_NORM Scales vector v down so that ||v|| <= v_max (direction preserved).
n = norm(v);
if n > v_max
    v = v * (v_max / n);
end
end
