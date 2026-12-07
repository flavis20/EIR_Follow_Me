function kf = kf_cv_init(dt, sigma_a, sigma_p0, sigma_v0)
% KF_CV_INIT Initializes a 3D Constant-Velocity Kalman Filter in NED.

% identity 3x3 matrix
I3 = eye(3);
% null 3x3 matrix
O3 = zeros(3);

% time setp - campionamento
kf.dt = dt;

% transition matrix pk+1 = pk + Delta_t*v_k with vk white gaussian noise
kf.F  = [I3, dt * I3;
    O3,      I3];

% noise covariance 
kf.Q  = (sigma_a^2) * [(dt^4 / 4) * I3, (dt^3 / 2) * I3;
    (dt^3 / 2) * I3,      (dt^2) * I3];

% observation matrix 
kf.H  = [I3, O3];

% estmation vector initialized to 0 
kf.x_hat       = zeros(6, 1); % vettore in cui prime 3 righe sono posizione le altre 3 velocità
kf.P           = diag([sigma_p0^2 * ones(1, 3), sigma_v0^2 * ones(1, 3)]);
kf.initialized = false;
end