function lidar = simulateLiDAR(gt, rate_hz, cfg)
% simulateLiDAR  Synthetic LiDAR odometry (pose + ICP fitness).
%   lidar = simulateLiDAR(gt, rate_hz, cfg)
%
% cfg (optional):
%   p_std        = 0.03   position noise std [m]
%   th_std       = 0.005  orientation noise std [rad]
%   fitness_base = 0.02   baseline ICP residual (lower = better)
%   degrade_t    = []     time windows that worsen fitness
%
% Output lidar struct:
%   lidar.t        1xM
%   lidar.p_meas   3xM
%   lidar.q_meas   4xM
%   lidar.fitness  1xM  ICP residual (drives adaptive R)

    if nargin < 3, cfg = struct; end
    cfg = setdef(cfg, 'p_std', 0.03);
    cfg = setdef(cfg, 'th_std', 0.005);
    cfg = setdef(cfg, 'fitness_base', 0.02);
    cfg = setdef(cfg, 'degrade_t', []);

    t_l = gt.t(1):(1/rate_hz):gt.t(end);
    M = numel(t_l);

    p_meas  = zeros(3,M);
    q_meas  = zeros(4,M);
    fitness = cfg.fitness_base * (1 + 0.3*abs(randn(1,M)));

    for k = 1:size(cfg.degrade_t,1)
        w = cfg.degrade_t(k,:);
        idx = t_l >= w(1) & t_l <= w(2);
        fitness(idx) = 0.2 + 0.1*abs(randn(1,nnz(idx)));
    end

    for k = 1:M
        p_true = interp1(gt.t, gt.p', t_l(k))';
        eul_true = interp1(gt.t, gt.eul', t_l(k))';

        p_meas(:,k) = p_true + cfg.p_std*randn(3,1);
        q_true = MsfEkf.eul2quat(eul_true);
        dq = MsfEkf.axisangle2quat(cfg.th_std*randn(3,1));
        q_meas(:,k) = MsfEkf.quatMul(q_true, dq);
    end

    lidar.t       = t_l;
    lidar.p_meas  = p_meas;
    lidar.q_meas  = q_meas;
    lidar.fitness = fitness;
end

function s = setdef(s, f, v)
    if ~isfield(s, f), s.(f) = v; end
end
