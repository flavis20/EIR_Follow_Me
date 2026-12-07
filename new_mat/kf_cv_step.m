function [kf, innov] = kf_cv_step(kf, z_ned, R_meas_ned, meas_valid)
% KF_CV_STEP Runs one Predict (+ optional Update) cycle of the CV Kalman Filter.
% at each iteration
innov = NaN(3, 1);

% Initialize filter state on the very first valid measurement
if ~kf.initialized
    if meas_valid
        kf.x_hat       = [z_ned; zeros(3, 1)];
        kf.P(1:3, 1:3) = R_meas_ned; % incertezza
        kf.initialized = true;
    end
    return;
end

% PREDICT (always runs at control rate)
x_pred = kf.F * kf.x_hat; % state prediction
P_pred = kf.F * kf.P * kf.F' + kf.Q; % covariance prediction

% al primo fotogramma valido della camera vettore estimation kf.x_hat
% inizializzato alla prima misura 
% UPDATE (only when a valid camera measurement is available), predict +
% correction (update)
if meas_valid
    innov = z_ned - kf.H * x_pred; % innovation, difference between measurement position and filter expectation
    S     = kf.H * P_pred * kf.H' + R_meas_ned; % innovation covariance
    K     = (P_pred * kf.H') / S; % kalman gain 

    I6       = eye(6);
    IKH      = I6 - K * kf.H;
    kf.x_hat = x_pred + K * innov; % update of state
    kf.P     = IKH * P_pred * IKH' + K * R_meas_ned * K'; % update covariance
else
    % if final estimation is equal with prediction, nothing to correct,
    % solo predict 
    kf.x_hat = x_pred;
    kf.P     = P_pred;
end
end