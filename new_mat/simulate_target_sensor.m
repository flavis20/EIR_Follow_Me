function [z_ned, R_meas_ned, meas_valid] = simulate_target_sensor( ...
    p_bill_ned, p_drone, R_drone, ~, k, sensor)
% SIMULATE_TARGET_SENSOR Simulates a noisy 3D onboard sensor (camera/range) in NED.
% Baseline version for Kalman Filter validation (no FOV/occlusion dropouts).

% Simulare un sensore in questo modo significa sostituire 
% la modellazione grafica/ottica (immagini RGB-D e algoritmi 
% di computer vision in CoppeliaSim) con il suo modello matematico equivalente,
% replicando le tre caratteristiche fisiche di una camera stereo o di un 
% sensore di profondità montato sul drone: frequenza di acquisizione finita, 
% punto di vista solidale al corpo e rumore direzionale (anisotropo). 

z_ned      = NaN(3, 1);
R_meas_ned = eye(3);
meas_valid = false;

% sensore reale non fornisce dati continui ne alla stessa frequenza del
% controllore di volo (nel nostro loop a 20 Hz delta_t = 0.05s)
% 1. Sensor sampling rate (1 measurement every 2 control steps -> 10 Hz)
% nei passi dispari del cilo k = 2, 4, .. simula l'intervallo in cui ancora
% non è pronto per un nuvoo fotogramma restituisce meas_valid = false e z_ned = NaN
% nei passi pari invece genere una misura valida quetso costringue il filtro di 
% Kalman ad alternare passi di sola predizione a passi di predizione +
% correzione
if mod(k - 1, sensor.sample_every) ~= 0
    return;
end

% 2. True relative position in drone body frame (FRD)
% dove si trova bill rispetto alla propria lente espresso nel sistema di
% riferimento del body del drone 
r_body = R_drone' * (p_bill_ned - p_drone);

% 3. Add anisotropic Gaussian noise in body frame and transform back to NED
% in unp stereo RGB_D l'incertezza di misura non è una sfera uguale in
% tutte le direzioni ma un ellisoide allungato lungo asse ottico 
% il sensore è molto preciso in alcune direzioni e più impreciso in altre
Sigma_b = diag([sensor.sigma_lat^2, sensor.sigma_depth^2, sensor.sigma_vert^2]);
noise_b = [sensor.sigma_lat; sensor.sigma_depth; sensor.sigma_vert] .* randn(3, 1);


% ritorno in NED e rotazione della covarianza affinche il fitlro di Kalman
% sappia in quale direzione geografica N o E la misura della camera è +
% imprecisa 
z_body     = r_body + noise_b;
z_ned      = p_drone + R_drone * z_body;
R_meas_ned = R_drone * Sigma_b * R_drone';
meas_valid = true;
end