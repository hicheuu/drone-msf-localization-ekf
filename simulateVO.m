function vo = simulateVO(gt, rate_hz, cfg)
% simulateVO  Synthetic Visual Odometry output (absolute pose + noise).
%   vo = simulateVO(gt, rate_hz, cfg)
%
% cfg (optional):
%   p_std       = 0.05  position noise std [m]
%   th_std      = 0.01  orientation noise std [rad]
%   n_nominal   = 300   nominal number of feature matches
%   n_degrade_t = []    time windows [t_start t_end] where matches drop
%
% Output vo struct (vectors over M VO samples):
%   vo.t      1xM
%   vo.p_meas 3xM
%   vo.q_meas 4xM
%   vo.n_match 1xM   feature matches count (drives adaptive R)

    if nargin < 3, cfg = struct; end
    cfg = setdef(cfg, 'p_std', 0.05);
    cfg = setdef(cfg, 'th_std', 0.01);
    cfg = setdef(cfg, 'n_nominal', 300);
    cfg = setdef(cfg, 'n_degrade_t', []);

    t_vo = gt.t(1):(1/rate_hz):gt.t(end);
    M = numel(t_vo);
    p_meas = zeros(3,M);
    q_meas = zeros(4,M);
    n_match = cfg.n_nominal*ones(1,M) + round(30*randn(1,M));
    n_match = max(n_match, 20);

    % Force degradation windows
    for k = 1:size(cfg.n_degrade_t,1)
        w = cfg.n_degrade_t(k,:);
        idx = t_vo >= w(1) & t_vo <= w(2);
        n_match(idx) = max(15, round(50 + 20*randn(1,nnz(idx))));
    end

    for k = 1:M
        % Interpolate gt at t_vo(k)
        p_true = interp1(gt.t, gt.p', t_vo(k))';
        eul_true = interp1(gt.t, gt.eul', t_vo(k))';

        p_meas(:,k) = p_true + cfg.p_std*randn(3,1);
        q_true = MsfEkf.eul2quat(eul_true);
        dq = MsfEkf.axisangle2quat(cfg.th_std*randn(3,1));
        q_meas(:,k) = MsfEkf.quatMul(q_true, dq);
    end

    vo.t       = t_vo;
    vo.p_meas  = p_meas;
    vo.q_meas  = q_meas;
    vo.n_match = n_match;
end

function s = setdef(s, f, v)
    if ~isfield(s, f), s.(f) = v; end
end
