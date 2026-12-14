function [kf, innov] = kf_cv_step(kf, z_ned, R_meas_ned, meas_valid)
% KF_CV_STEP One predict (+ optional update) cycle of the constant-velocity KF.
% Predict runs at every control step; update runs only when a valid camera
% measurement is available.
innov = NaN(3, 1);

%% Initialization on the first valid measurement
if ~kf.initialized
    if meas_valid
        kf.x_hat       = [z_ned; zeros(3, 1)];
        kf.P(1:3, 1:3) = R_meas_ned;   % initial position uncertainty = sensor covariance
        kf.initialized = true;
    end
    return;
end

%% Predict
x_pred = kf.F * kf.x_hat;
P_pred = kf.F * kf.P * kf.F' + kf.Q;

%% Update
if meas_valid
    innov = z_ned - kf.H * x_pred;               % measurement - prediction
    S     = kf.H * P_pred * kf.H' + R_meas_ned;  % innovation covariance
    K     = (P_pred * kf.H') / S;                % Kalman gain

    % Joseph form keeps P symmetric and positive definite
    IKH      = eye(6) - K * kf.H;
    kf.x_hat = x_pred + K * innov;
    kf.P     = IKH * P_pred * IKH' + K * R_meas_ned * K';
else
    % No measurement: keep the prediction
    kf.x_hat = x_pred;
    kf.P     = P_pred;
end
end
