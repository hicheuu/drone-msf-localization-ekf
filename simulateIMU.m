function imu = simulateIMU(gt, cfg)
% simulateIMU  Synthetic IMU at gt sample rate.
%   imu = simulateIMU(gt, cfg)
%
% cfg (optional) fields with defaults:
%   noise_a  = 0.05   accel white noise std [m/s^2]
%   noise_g  = 0.002  gyro  white noise std [rad/s]
%   bias_a0  = [0.02; -0.01; 0.03]   constant-ish accel bias
%   bias_g0  = [0.001; 0.001; -0.002]
%   bias_a_rw= 1e-4   accel bias random walk
%   bias_g_rw= 1e-5   gyro  bias random walk
%
% Output imu struct:
%   imu.t      1xN
%   imu.a_meas 3xN  specific force in body frame (what accelerometer reads)
%   imu.w_meas 3xN  gyro reading in body frame
%   imu.bias_a 3xN  true accel bias trajectory
%   imu.bias_g 3xN  true gyro  bias trajectory

    if nargin < 2, cfg = struct; end
    cfg = setdef(cfg, 'noise_a',  0.05);
    cfg = setdef(cfg, 'noise_g',  0.002);
    cfg = setdef(cfg, 'bias_a0',  [0.02; -0.01; 0.03]);
    cfg = setdef(cfg, 'bias_g0',  [0.001; 0.001; -0.002]);
    cfg = setdef(cfg, 'bias_a_rw',1e-4);
    cfg = setdef(cfg, 'bias_g_rw',1e-5);

    N = numel(gt.t);
    g_ned = [0;0;9.81];

    imu.t = gt.t;
    imu.a_meas = zeros(3, N);
    imu.w_meas = zeros(3, N);
    imu.bias_a = zeros(3, N);
    imu.bias_g = zeros(3, N);

    ba = cfg.bias_a0(:);
    bg = cfg.bias_g0(:);

    for k = 1:N
        R = MsfEkf.quat2rot(gt.q(:,k));
        f_body = R' * (gt.a_world(:,k) - g_ned);
        a_m = f_body + ba + cfg.noise_a*randn(3,1);
        w_m = gt.w_body(:,k) + bg + cfg.noise_g*randn(3,1);

        imu.a_meas(:,k) = a_m;
        imu.w_meas(:,k) = w_m;
        imu.bias_a(:,k) = ba;
        imu.bias_g(:,k) = bg;

        % Random walk bias
        if k < N
            dt = gt.dt(k+1);
            ba = ba + cfg.bias_a_rw*sqrt(dt)*randn(3,1);
            bg = bg + cfg.bias_g_rw*sqrt(dt)*randn(3,1);
        end
    end
end

function s = setdef(s, f, v)
    if ~isfield(s, f), s.(f) = v; end
end
