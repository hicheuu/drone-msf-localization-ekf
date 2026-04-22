function gps = simulateGPS(gt, rate_hz, cfg)
% simulateGPS  Synthetic GPS position with HDOP/CN0 quality metadata.
%   gps = simulateGPS(gt, rate_hz, cfg)
%
% cfg (optional):
%   p_std       = 1.0    baseline position noise std [m]
%   hdop_base   = 1.2
%   cn0_base    = 42     dB-Hz
%   n_sat_base  = 9
%   outage_t    = []     Nx2 list of GPS outage windows
%   degrade_t   = []     Nx2 list of degradation windows
%
% Output gps struct:
%   gps.t      1xM
%   gps.p_meas 3xM
%   gps.hdop   1xM
%   gps.cn0    1xM
%   gps.n_sat  1xM
%   gps.valid  1xM (logical)

    if nargin < 3, cfg = struct; end
    cfg = setdef(cfg, 'p_std', 1.0);
    cfg = setdef(cfg, 'hdop_base', 1.2);
    cfg = setdef(cfg, 'cn0_base', 42);
    cfg = setdef(cfg, 'n_sat_base', 9);
    cfg = setdef(cfg, 'outage_t', []);
    cfg = setdef(cfg, 'degrade_t', []);

    t_g = gt.t(1):(1/rate_hz):gt.t(end);
    M = numel(t_g);

    hdop  = cfg.hdop_base * (1 + 0.1*abs(randn(1,M)));
    cn0   = cfg.cn0_base - abs(1.5*randn(1,M));
    n_sat = cfg.n_sat_base * ones(1,M) - round(abs(randn(1,M)));
    valid = true(1, M);

    % Degradation
    for k = 1:size(cfg.degrade_t,1)
        w = cfg.degrade_t(k,:);
        idx = t_g >= w(1) & t_g <= w(2);
        hdop(idx)  = 4.0 + abs(randn(1,nnz(idx)));
        cn0(idx)   = 25 + 2*abs(randn(1,nnz(idx)));
        n_sat(idx) = 5;
    end

    % Total outage
    for k = 1:size(cfg.outage_t,1)
        w = cfg.outage_t(k,:);
        idx = t_g >= w(1) & t_g <= w(2);
        valid(idx) = false;
    end

    p_meas = zeros(3, M);
    for k = 1:M
        p_true = interp1(gt.t, gt.p', t_g(k))';
        noise_scale = cfg.p_std * max(1, hdop(k)/cfg.hdop_base);
        p_meas(:,k) = p_true + noise_scale*randn(3,1);
    end

    gps.t      = t_g;
    gps.p_meas = p_meas;
    gps.hdop   = hdop;
    gps.cn0    = cn0;
    gps.n_sat  = n_sat;
    gps.valid  = valid;
end

function s = setdef(s, f, v)
    if ~isfield(s, f), s.(f) = v; end
end
