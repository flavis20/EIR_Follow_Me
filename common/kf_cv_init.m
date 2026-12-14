function kf = kf_cv_init(dt, sigma_a, sigma_p0, sigma_v0)
% KF_CV_INIT Initializes a 3D constant-velocity Kalman filter (NED).
%   State x = [position (3); velocity (3)].
%   dt       : filter time step [s]
%   sigma_a  : process noise, std of the unmodelled acceleration [m/s^2]
%   sigma_p0, sigma_v0 : initial position / velocity std

I3 = eye(3);
O3 = zeros(3);

kf.dt = dt;

% Constant-velocity transition: p_{k+1} = p_k + dt*v_k, v_{k+1} = v_k
kf.F = [I3, dt * I3;
        O3,      I3];

% Process noise from white-noise acceleration
kf.Q = (sigma_a^2) * [(dt^4 / 4) * I3, (dt^3 / 2) * I3;
                      (dt^3 / 2) * I3,      (dt^2) * I3];

% Only the position is measured
kf.H = [I3, O3];

kf.x_hat       = zeros(6, 1);
kf.P           = diag([sigma_p0^2 * ones(1, 3), sigma_v0^2 * ones(1, 3)]);
kf.initialized = false;   % set on the first valid measurement
end
