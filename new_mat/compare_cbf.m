%% COMPARE_CBF - Confronto CBF Analitica vs CBF-QP e Baseline vs Twist (Visibility CBF)
% Imposta compare_mode:
%   'method' -> confronts results_analytical.mat vs results_qp.mat
%   'twist'  -> confronts results_qp_vis0.mat (Baseline) vs results_qp_vis1.mat (Visibility CBF)
clear; clc; close all;

compare_mode = 'twist';   % 'method' | 'twist'

if strcmpi(compare_mode, 'twist')
    file1  = 'results_qp_vis0.mat';
    file2  = 'results_qp_vis1.mat';
    label1 = 'Baseline (No VisCBF)';
    label2 = 'Twist (VisCBF)';
    fig_title = 'Baseline vs Visibility CBF (Twist M3)';
else
    file1  = 'results_analytical.mat';
    file2  = 'results_qp.mat';
    label1 = 'Analytical';
    label2 = 'CBF-QP';
    fig_title = 'CBF Analytical vs CBF-QP';
end

if ~isfile(file1) || ~isfile(file2)
    error('File mancanti (%s o %s): esegui prima M2.m nelle due configurazioni.', file1, file2);
end

A = load(file1); rA = A.res;
Q = load(file2); rQ = Q.res;

idxA = max(1, round(rA.t_takeoff / rA.dt)):length(rA.t_hist);
idxQ = max(1, round(rQ.t_takeoff / rQ.dt)):length(rQ.t_hist);

t_mean_A = 1e3 * mean(rA.t_cbf_hist);
t_mean_Q = 1e3 * mean(rQ.t_cbf_hist);
speedup  = t_mean_Q / max(t_mean_A, 1e-9);

%% comparative table
fprintf('\n=====================================================================\n');
fprintf('  CONFRONTO: %s vs %s\n', label1, label2);
fprintf('=====================================================================\n');
fprintf('%-38s | %14s | %14s\n', 'Metrica', label1, label2);
fprintf('---------------------------------------------------------------------\n');
fprintf('%-38s | %12.3f m | %12.3f m\n', 'Trajectory error RMS', ...
    rms(rA.err_follow_hist(idxA)), rms(rQ.err_follow_hist(idxQ)));
fprintf('%-38s | %12.3f m | %12.3f m\n', 'Trajectory error Max', ...
    max(rA.err_follow_hist(idxA)), max(rQ.err_follow_hist(idxQ)));
fprintf('%-38s | %12.3f m | %12.3f m\n', 'Min dist. static cylinders', ...
    min(rA.min_dist_hist), min(rQ.min_dist_hist));
if rA.num_dyn_obs > 0 && rQ.num_dyn_obs > 0
    fprintf('%-38s | %12.3f m | %12.3f m\n', 'Min dist. moving obstacles', ...
        min(rA.min_dist_dyn_hist), min(rQ.min_dist_dyn_hist));
end
if isfield(rA, 'visible_hist') && isfield(rQ, 'visible_hist')
    fprintf('%-38s | %12.1f %% | %12.1f %%\n', 'Target visible time', ...
        100 * mean(rA.visible_hist(idxA)), 100 * mean(rQ.visible_hist(idxQ)));
    fprintf('%-38s | %12.1f %% | %12.1f %%\n', 'Target occluded time', ...
        100 * mean(rA.occluded_hist(idxA)), 100 * mean(rQ.occluded_hist(idxQ)));
    losA = rA.los_clear_hist(idxA); losA = losA(isfinite(losA));
    losQ = rQ.los_clear_hist(idxQ); losQ = losQ(isfinite(losQ));
    if ~isempty(losA) && ~isempty(losQ)
        fprintf('%-38s | %12.3f m | %12.3f m\n', 'Min LOS cylinder clearance', ...
            min(losA), min(losQ));
    end
end
fprintf('%-38s | %12.1f %% | %12.1f %%\n', 'Active time CBF (total)', ...
    100 * mean(rA.cbf_active_hist), 100 * mean(rQ.cbf_active_hist));
fprintf('%-38s | %14d | %14d\n', 'CBF switches (total)', ...
    rA.switches, rQ.switches);
fprintf('%-38s | %10.2f /s | %10.2f /s\n', 'CBF switches rate', ...
    rA.switches / (rA.t_hist(end) + rA.dt), rQ.switches / (rQ.t_hist(end) + rQ.dt));
fprintf('%-38s | %9.3f m/s2 | %9.3f m/s2\n', 'Intervention ||u_safe-u*|| RMS', ...
    rms(rA.u_diff_hist), rms(rQ.u_diff_hist));
fprintf('%-38s | %9.3f m/s2 | %9.3f m/s2\n', 'Intervention ||u_safe-u*|| Max', ...
    max(rA.u_diff_hist), max(rQ.u_diff_hist));
fprintf('%-38s | %11.3f ms | %11.3f ms\n', 'Solve time mean', t_mean_A, t_mean_Q);
fprintf('%-38s | %11.3f ms | %11.3f ms\n', 'Solve time max', ...
    1e3 * max(rA.t_cbf_hist), 1e3 * max(rQ.t_cbf_hist));
if strcmpi(compare_mode, 'method')
    fprintf('%-38s | %14s | %12.2e\n', 'QP max slack', '-', max(rQ.slack_hist));
    fprintf('---------------------------------------------------------------------\n');
    fprintf('Speedup %s rispetto a %s: %.1fx\n', label1, label2, speedup);
end
fprintf('=====================================================================\n');

%% comparative graph
figure('Name', fig_title, 'Color', 'w', 'Position', [80 80 1150 750]);

% 2D map with cylinders
subplot(2,2,1);
plot(rA.pos_bill_hist(2,:), rA.pos_bill_hist(1,:), 'g--', 'LineWidth', 1.5); hold on;
plot(rA.pos_drone_hist(2,:), rA.pos_drone_hist(1,:), 'b-', 'LineWidth', 1.6);
plot(rQ.pos_drone_hist(2,:), rQ.pos_drone_hist(1,:), 'r-.', 'LineWidth', 1.6);
plot(rA.P_obs_xy(2,:), rA.P_obs_xy(1,:), 'k.', 'MarkerSize', 10);
if isfield(rA, 'r_obs_static')
    th = linspace(0, 2*pi, 36);
    for i = 1:size(rA.P_obs_xy, 2)
        plot(rA.P_obs_xy(2,i) + rA.r_obs_static(i)*cos(th), ...
             rA.P_obs_xy(1,i) + rA.r_obs_static(i)*sin(th), 'k-', 'LineWidth', 1.4);
    end
end
leg = {'Bill (true)', ['Drone (' label1 ')'], ['Drone (' label2 ')'], 'Static cylinders'};
if rA.num_dyn_obs > 0
    for i = 1:rA.num_dyn_obs
        plot(squeeze(rA.pos_dyn_hist(2,i,:)), squeeze(rA.pos_dyn_hist(1,i,:)), 'm:', 'LineWidth', 1.3);
        leg{end+1} = sprintf('Person%d', i); 
    end
end
axis equal; grid on; xlabel('Est [m]'); ylabel('Nord [m]');
legend(leg, 'Location', 'best');
title(['Traiettoria 2D: ' label1 ' vs ' label2]);

% minimum distance from obstacles
subplot(2,2,2);
plot(rA.t_hist, rA.min_dist_hist, 'b-', 'LineWidth', 1.5); hold on;
plot(rQ.t_hist, rQ.min_dist_hist, 'r-.', 'LineWidth', 1.5);
leg_d = {['Static (' label1 ')'], ['Static (' label2 ')']};
if rA.num_dyn_obs > 0 && rQ.num_dyn_obs > 0
    plot(rA.t_hist, rA.min_dist_dyn_hist, 'c-', 'LineWidth', 1.3);
    plot(rQ.t_hist, rQ.min_dist_dyn_hist, 'm-.', 'LineWidth', 1.3);
    leg_d = [leg_d, {['Moving (' label1 ')'], ['Moving (' label2 ')']}];
end
yline(0, 'k--', 'Collision', 'LineWidth', 1.2);
grid on; xlabel('t [s]'); ylabel('Distance [m]');
legend(leg_d, 'Location', 'best');
title('Distanza minima dagli ostacoli');

%  CBF norm ||u_safe - u*||
subplot(2,2,3);
plot(rA.t_hist, rA.u_diff_hist, 'b-', 'LineWidth', 1.4); hold on;
plot(rQ.t_hist, rQ.u_diff_hist, 'r-.', 'LineWidth', 1.4);
grid on; xlabel('t [s]'); ylabel('[m/s^2]');
legend(label1, label2);
title('Intervento di sicurezza ||u_{safe} - u^*||');

%  calcus time for step ( LOS clearance for twist)
subplot(2,2,4);
if strcmpi(compare_mode, 'twist') && isfield(rA, 'los_clear_hist')
    plot(rA.t_hist, rA.los_clear_hist, 'b-', 'LineWidth', 1.4); hold on;
    plot(rQ.t_hist, rQ.los_clear_hist, 'r-.', 'LineWidth', 1.4);
    yline(0, 'k--', 'Occlusion (<0)', 'LineWidth', 1.2);
    grid on; xlabel('t [s]'); ylabel('LOS clearance [m]');
    legend(label1, label2);
    title('Distanza minima della linea di vista dai cilindri');
else
    semilogy(rA.t_hist, max(1e3 * rA.t_cbf_hist, 1e-4), 'b-', 'LineWidth', 1.3); hold on;
    semilogy(rQ.t_hist, max(1e3 * rQ.t_cbf_hist, 1e-4), 'r-', 'LineWidth', 1.3);
    grid on; xlabel('t [s]'); ylabel('Tempo [ms] (log)');
    legend(sprintf('%s (mean %.3f ms)', label1, t_mean_A), ...
           sprintf('%s (mean %.3f ms)', label2, t_mean_Q));
    title('Tempo di calcolo per step');
end
