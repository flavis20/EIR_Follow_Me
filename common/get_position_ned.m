function p_ned = get_position_ned(sim, handle)
% GET_POSITION_NED Reads an object position from CoppeliaSim and returns it in NED.
p_sim = cell2mat(sim.getObjectPosition(handle, -1))';
[p_ned, ~, ~, ~] = sim2ned(p_sim, zeros(3, 1), eye(3), zeros(3, 1));
end
