% main_simulation.m
% MSF Localization Engine — Front-end (EKF 15-state) closed-loop prototype.
%
% Pipeline (per-tick):
%   IMU tick arrives              -> ekf.predict()
%   VO sample ready (30 Hz)       -> ekf.updatePose() with adaptive R
%   LiDAR sample ready (10 Hz)    -> ekf.updatePose() with adaptive R
%   GPS sample valid (5 Hz)       -> ekf.updateGPS()  with adaptive R
%   Back-end keyframe (1 Hz)      -> ekf.resetFromOptimized()
%
% Scenarios (switch below):
%   'normal'        : healthy sensors
%   'gps_outage'    : GPS cut for 10–20s
%   'vo_degrade'    : feature matches drop during 8–14s
%   'all_stress'    : combined

clear; clc;
% Portable RNG seeding (Octave lacks rng(); MATLAB supports both forms).
try
    rng(42);
catch
    rand('state', 42);
    randn('state', 42);
end

% ---------- Configuration ----------
scenario  = 'normal';        % 'normal' | 'gps_outage' | 'vo_degrade' | 'all_stress'
t_end     = 30;
imu_hz    = 200;
vo_hz     = 30;
lidar_hz  = 10;
gps_hz    = 5;
kf_hz     = 1;               % back-end keyframe rate

% ---------- Ground truth ----------
t_imu = 0:(1/imu_hz):t_end;
gt = generateTrajectory(t_imu, 'figure8');

% ---------- Scenario-specific sensor config ----------
vo_cfg    = struct;
lidar_cfg = struct;
gps_cfg   = struct;

switch scenario
    case 'normal'
        % defaults
    case 'gps_outage'
        gps_cfg.outage_t = [10 20];
    case 'vo_degrade'
        vo_cfg.n_degrade_t = [8 14];
    case 'all_stress'
        gps_cfg.outage_t   = [10 20];
        vo_cfg.n_degrade_t = [8 14];
        lidar_cfg.degrade_t= [15 18];
end

imu   = simulateIMU(gt);
vo    = simulateVO(gt,    vo_hz,    vo_cfg);
lidar = simulateLiDAR(gt, lidar_hz, lidar_cfg);
gps   = simulateGPS(gt,   gps_hz,   gps_cfg);
fb    = mockBackend(gt,   kf_hz);

% ---------- Init EKF with small offset from truth (realism) ----------
p0 = gt.p(:,1) + [0.3; -0.2; 0.1];
v0 = gt.v(:,1) + 0.05*randn(3,1);
q0 = gt.q(:,1);
b_a0 = zeros(3,1);
b_g0 = zeros(3,1);
P0 = blkdiag( ...
    4.0*eye(3), ...       % position  [m^2]  sigma = 2m
    1.0*eye(3), ...       % velocity  [(m/s)^2] sigma = 1 m/s
    0.1*eye(3), ...       % orientation [rad^2] sigma ~= 0.32 rad
    0.04*eye(3), ...      % accel bias  sigma = 0.2 m/s^2
    1e-3*eye(3));         % gyro bias   sigma ~= 0.03 rad/s

ekf = MsfEkf(p0, v0, q0, b_a0, b_g0, P0);

% ---------- Sensor queues (iterators) ----------
vo_idx    = 1;
lidar_idx = 1;
gps_idx   = 1;
fb_idx    = 1;

N = numel(t_imu);

% Stats
stats.vo_accept    = 0;  stats.vo_reject    = 0;
stats.lidar_accept = 0;  stats.lidar_reject = 0;
stats.gps_accept   = 0;  stats.gps_reject   = 0;  stats.gps_skipped = 0;
stats.fb_applied   = 0;

fprintf('[sim] scenario = %s, duration = %.1fs, imu rate = %d Hz\n', ...
    scenario, t_end, imu_hz);
tic;
for k = 1:N
    t  = t_imu(k);
    dt = gt.dt(k);

    % 1) IMU predict
    if k > 1
        ekf.predict(imu.a_meas(:,k), imu.w_meas(:,k), dt);
    end

    % 2) VO update (if a sample's time has passed)
    while vo_idx <= numel(vo.t) && vo.t(vo_idx) <= t + 1e-9
        z = [vo.p_meas(:,vo_idx); vo.q_meas(:,vo_idx)];
        R = ekf.adaptiveR_vo(vo.n_match(vo_idx), 300);
        [ok,~] = ekf.updatePose(z, R);
        stats.vo_accept = stats.vo_accept + ok;
        stats.vo_reject = stats.vo_reject + (1-ok);
        vo_idx = vo_idx + 1;
    end

    % 3) LiDAR update
    while lidar_idx <= numel(lidar.t) && lidar.t(lidar_idx) <= t + 1e-9
        z = [lidar.p_meas(:,lidar_idx); lidar.q_meas(:,lidar_idx)];
        R = ekf.adaptiveR_lidar(lidar.fitness(lidar_idx));
        [ok,~] = ekf.updatePose(z, R);
        stats.lidar_accept = stats.lidar_accept + ok;
        stats.lidar_reject = stats.lidar_reject + (1-ok);
        lidar_idx = lidar_idx + 1;
    end

    % 4) GPS update (only if valid — quality gating)
    while gps_idx <= numel(gps.t) && gps.t(gps_idx) <= t + 1e-9
        if gps.valid(gps_idx) && gps.hdop(gps_idx) < 5.0 ...
                              && gps.cn0(gps_idx)  > 30    ...
                              && gps.n_sat(gps_idx) >= 6
            R = ekf.adaptiveR_gps(gps.hdop(gps_idx), gps.cn0(gps_idx));
            [ok,~] = ekf.updateGPS(gps.p_meas(:,gps_idx), R);
            stats.gps_accept = stats.gps_accept + ok;
            stats.gps_reject = stats.gps_reject + (1-ok);
        else
            stats.gps_skipped = stats.gps_skipped + 1;
        end
        gps_idx = gps_idx + 1;
    end

    % 5) Back-end feedback
    if fb.enabled
        while fb_idx <= numel(fb.t) && fb.t(fb_idx) <= t + 1e-9
            ekf.resetFromOptimized(fb.p_opt(:,fb_idx), fb.q_opt(:,fb_idx));
            stats.fb_applied = stats.fb_applied + 1;
            fb_idx = fb_idx + 1;
        end
    end

    % Log at IMU rate
    ekf.logStep(t);
end
elapsed = toc;
fprintf('[sim] done in %.2fs (%.0fx real-time)\n', elapsed, t_end/elapsed);

% ---------- Metrics ----------
p_est = ekf.log_p;
p_gt  = interp1(gt.t, gt.p', ekf.log_t)';
err   = p_est - p_gt;
ate   = sqrt(mean(sum(err.^2, 1)));
maxe  = sqrt(max(sum(err.^2, 1)));
fprintf('\n== Results ==\n');
fprintf('  ATE (RMSE)      : %.3f m\n', ate);
fprintf('  Max position err: %.3f m\n', maxe);
fprintf('  VO   update     : accept %d / reject %d\n', stats.vo_accept, stats.vo_reject);
fprintf('  LiDAR update    : accept %d / reject %d\n', stats.lidar_accept, stats.lidar_reject);
fprintf('  GPS  update     : accept %d / reject %d / skipped %d\n', ...
    stats.gps_accept, stats.gps_reject, stats.gps_skipped);
fprintf('  Back-end resets : %d\n', stats.fb_applied);

% ---------- Log files (numerical dumps for analysis) ----------
log_dir = fullfile(pwd, 'logs');
if ~exist(log_dir, 'dir'), mkdir(log_dir); end

% (a) Summary text
summary_path = fullfile(log_dir, sprintf('%s_summary.txt', scenario));
fid = fopen(summary_path, 'w');
fprintf(fid, '=== MSF Localization EKF Simulation Summary ===\n');
fprintf(fid, 'scenario         : %s\n', scenario);
fprintf(fid, 'duration         : %.2f s\n', t_end);
fprintf(fid, 'imu_rate         : %d Hz\n', imu_hz);
fprintf(fid, 'vo_rate          : %d Hz\n', vo_hz);
fprintf(fid, 'lidar_rate       : %d Hz\n', lidar_hz);
fprintf(fid, 'gps_rate         : %d Hz\n', gps_hz);
fprintf(fid, 'keyframe_rate    : %d Hz\n', kf_hz);
fprintf(fid, 'wallclock_time   : %.3f s (%.1fx real-time)\n', elapsed, t_end/elapsed);
fprintf(fid, '-----------------------------------------------\n');
fprintf(fid, 'ATE_rmse_m       : %.6f\n', ate);
fprintf(fid, 'max_pos_err_m    : %.6f\n', maxe);
err_axis = p_est - p_gt;
err_rmse_n = sqrt(mean(err_axis(1,:).^2));
err_rmse_e = sqrt(mean(err_axis(2,:).^2));
err_rmse_d = sqrt(mean(err_axis(3,:).^2));
fprintf(fid, 'rmse_N_m         : %.6f\n', err_rmse_n);
fprintf(fid, 'rmse_E_m         : %.6f\n', err_rmse_e);
fprintf(fid, 'rmse_D_m         : %.6f\n', err_rmse_d);
fprintf(fid, '-----------------------------------------------\n');
fprintf(fid, 'vo_accept        : %d\n', stats.vo_accept);
fprintf(fid, 'vo_reject        : %d\n', stats.vo_reject);
fprintf(fid, 'lidar_accept     : %d\n', stats.lidar_accept);
fprintf(fid, 'lidar_reject     : %d\n', stats.lidar_reject);
fprintf(fid, 'gps_accept       : %d\n', stats.gps_accept);
fprintf(fid, 'gps_reject       : %d\n', stats.gps_reject);
fprintf(fid, 'gps_skipped      : %d\n', stats.gps_skipped);
fprintf(fid, 'fb_applied       : %d\n', stats.fb_applied);
fprintf(fid, '-----------------------------------------------\n');
fprintf(fid, 'final_bias_accel : [%.5f %.5f %.5f]\n', ekf.b_a(1), ekf.b_a(2), ekf.b_a(3));
fprintf(fid, 'final_bias_gyro  : [%.5f %.5f %.5f]\n', ekf.b_g(1), ekf.b_g(2), ekf.b_g(3));
fprintf(fid, 'final_P_pos_diag : [%.4e %.4e %.4e]\n', ekf.log_Pd(1,end), ekf.log_Pd(2,end), ekf.log_Pd(3,end));
fprintf(fid, 'final_P_ori_diag : [%.4e %.4e %.4e]\n', ekf.log_Pd(7,end), ekf.log_Pd(8,end), ekf.log_Pd(9,end));
fclose(fid);
fprintf('[log] summary  -> %s\n', summary_path);

% (b) Time-series CSV (thinned to VO rate for readability: every 200/30 ~= 7 samples)
stride = max(1, round(imu_hz/10));     % ~10 Hz output
idx = 1:stride:numel(ekf.log_t);
ts_path = fullfile(log_dir, sprintf('%s_timeseries.csv', scenario));
fid = fopen(ts_path, 'w');
fprintf(fid, 't,p_est_x,p_est_y,p_est_z,p_gt_x,p_gt_y,p_gt_z,err_norm,v_est_x,v_est_y,v_est_z,b_a_x,b_a_y,b_a_z,b_g_x,b_g_y,b_g_z,P_xx,P_yy,P_zz\n');
t_s = ekf.log_t(idx);
p_s = ekf.log_p(:,idx);
v_s = ekf.log_v(:,idx);
ba_s= ekf.log_ba(:,idx);
bg_s= ekf.log_bg(:,idx);
Pd_s= ekf.log_Pd(:,idx);
g_s = interp1(gt.t, gt.p', t_s)';
for i = 1:numel(t_s)
    ei = p_s(:,i) - g_s(:,i);
    en = sqrt(sum(ei.^2));
    fprintf(fid, '%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4e,%.4e,%.4e\n', ...
        t_s(i), p_s(1,i),p_s(2,i),p_s(3,i), g_s(1,i),g_s(2,i),g_s(3,i), en, ...
        v_s(1,i),v_s(2,i),v_s(3,i), ba_s(1,i),ba_s(2,i),ba_s(3,i), bg_s(1,i),bg_s(2,i),bg_s(3,i), ...
        Pd_s(1,i),Pd_s(2,i),Pd_s(3,i));
end
fclose(fid);
fprintf('[log] timeseries -> %s\n', ts_path);

% ---------- Plots ----------
plotResults(gt, ekf, gps, scenario);

% Keep figure windows open. Set KEEP_OPEN=false to skip (batch mode).
KEEP_OPEN = true;
if KEEP_OPEN
    fprintf('\n[sim] Figures kept open. Close any figure window to exit.\n');
    try
        waitfor(gcf);      % block until last focused figure is closed
    catch
        input('Press Enter to close...', 's');
    end
end
