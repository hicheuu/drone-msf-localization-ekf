function plotResults(gt, ekf, gps, scenario_name)
% plotResults  Visualize EKF vs ground truth. Saves PNGs to ./figures/.

    if nargin < 4, scenario_name = ''; end

    % Output folder for PNG snapshots
    out_dir = fullfile(pwd, 'figures');
    if ~exist(out_dir, 'dir'), mkdir(out_dir); end
    tag = scenario_name;
    if isempty(tag), tag = 'run'; end

    t   = ekf.log_t;
    p_e = ekf.log_p;
    v_e = ekf.log_v;
    eul_e = ekf.log_eul;
    p_g = interp1(gt.t, gt.p', t)';
    v_g = interp1(gt.t, gt.v', t)';
    eul_g = interp1(gt.t, gt.eul', t)';

    % ----- Figure 1: 3D trajectory -----
    f1 = figure('Name',['3D trajectory — ' scenario_name]);
    plot3(gt.p(1,:), gt.p(2,:), -gt.p(3,:), 'k-', 'LineWidth', 2); hold on;
    plot3(p_e(1,:), p_e(2,:), -p_e(3,:), 'r--', 'LineWidth', 1.3);
    % Mark GPS samples
    if nargin >= 3 && ~isempty(gps)
        idx_valid = gps.valid;
        plot3(gps.p_meas(1,idx_valid), gps.p_meas(2,idx_valid), -gps.p_meas(3,idx_valid), ...
              'b.', 'MarkerSize', 6);
    end
    grid on; axis equal;
    xlabel('North (m)'); ylabel('East (m)'); zlabel('Up (m)');
    legend({'Ground truth','EKF estimate','GPS (valid)'}, 'Location','best');
    title(['3D Trajectory — scenario: ' scenario_name]);
    print(f1, fullfile(out_dir, sprintf('%s_1_trajectory.png', tag)), '-dpng', '-r120');

    % ----- Figure 2: position error over time -----
    f2 = figure('Name','Position error');
    err = p_e - p_g;
    err_norm = sqrt(sum(err.^2, 1));
    subplot(2,1,1);
    plot(t, err(1,:), 'r'); hold on;
    plot(t, err(2,:), 'g');
    plot(t, err(3,:), 'b'); grid on;
    xlabel('t (s)'); ylabel('error (m)');
    legend({'N err','E err','D err'}, 'Location','best');
    title('Position error per axis');

    subplot(2,1,2);
    plot(t, err_norm, 'k', 'LineWidth', 1.2); grid on;
    xlabel('t (s)'); ylabel('|err| (m)');
    title('Position error norm (ATE over time)');
    print(f2, fullfile(out_dir, sprintf('%s_2_poserr.png', tag)), '-dpng', '-r120');

    % ----- Figure 3: velocity + euler -----
    f3 = figure('Name','Velocity & orientation');
    subplot(2,1,1);
    plot(t, v_g(1,:), 'k-'); hold on; plot(t, v_e(1,:), 'r--');
    plot(t, v_g(2,:), 'k-');            plot(t, v_e(2,:), 'g--');
    plot(t, v_g(3,:), 'k-');            plot(t, v_e(3,:), 'b--');
    grid on; xlabel('t (s)'); ylabel('v (m/s)');
    title('Velocity: GT (solid) vs EKF (dashed)');

    subplot(2,1,2);
    plot(t, rad2deg(eul_g(3,:)), 'k-'); hold on;
    plot(t, rad2deg(eul_e(3,:)), 'r--');
    grid on; xlabel('t (s)'); ylabel('yaw (deg)');
    title('Yaw: GT vs EKF');
    print(f3, fullfile(out_dir, sprintf('%s_3_vel_yaw.png', tag)), '-dpng', '-r120');

    % ----- Figure 4: covariance diag (position) -----
    f4 = figure('Name','Covariance diagonal (position)');
    Pd = abs(ekf.log_Pd);   % abs to avoid log(negative) during transients
    semilogy(t, Pd(1,:), 'r'); hold on;
    semilogy(t, Pd(2,:), 'g');
    semilogy(t, Pd(3,:), 'b'); grid on;
    xlabel('t (s)'); ylabel('P diag (m^2)');
    legend({'P_{xx}','P_{yy}','P_{zz}'}, 'Location','best');
    title('Position covariance diagonals (log scale)');
    print(f4, fullfile(out_dir, sprintf('%s_4_covariance.png', tag)), '-dpng', '-r120');

    % ----- Figure 5: bias estimates -----
    f5 = figure('Name','Bias estimates');
    subplot(2,1,1);
    plot(t, ekf.log_ba', 'LineWidth', 1.1); grid on;
    xlabel('t (s)'); ylabel('b_a (m/s^2)'); title('Accel bias estimate');
    legend({'x','y','z'}, 'Location','best');
    subplot(2,1,2);
    plot(t, ekf.log_bg', 'LineWidth', 1.1); grid on;
    xlabel('t (s)'); ylabel('b_g (rad/s)'); title('Gyro bias estimate');
    legend({'x','y','z'}, 'Location','best');
    print(f5, fullfile(out_dir, sprintf('%s_5_bias.png', tag)), '-dpng', '-r120');

    fprintf('\n[plot] 5 PNG files saved to %s\n', out_dir);
end
