function fb = mockBackend(gt, rate_hz, cfg)
% mockBackend  Fake Factor Graph (iSAM2) feedback by adding small noise to GT.
%   fb = mockBackend(gt, rate_hz, cfg)
%
% This stands in for Team 3 (iSAM2 back-end). At each keyframe interval it
% emits "optimized" (p, q) for the EKF to reset with. We do NOT implement
% a real factor graph here — this is just to exercise the closed-loop
% reset logic and re-propagation code in MsfEkf.resetFromOptimized().
%
% cfg (optional):
%   p_std   = 0.2    optimized-pose position noise [m]
%   th_std  = 0.005  optimized-pose orientation noise [rad]
%   enabled = true   set false to disable feedback entirely
%
% Output fb struct:
%   fb.t      1xK  keyframe times
%   fb.p_opt  3xK
%   fb.q_opt  4xK
%   fb.enabled scalar

    if nargin < 3, cfg = struct; end
    cfg = setdef(cfg, 'p_std', 0.2);
    cfg = setdef(cfg, 'th_std', 0.005);
    cfg = setdef(cfg, 'enabled', true);

    t_k = gt.t(1):(1/rate_hz):gt.t(end);
    K = numel(t_k);
    p_opt = zeros(3,K);
    q_opt = zeros(4,K);
    for k = 1:K
        p_true = interp1(gt.t, gt.p', t_k(k))';
        eul_true = interp1(gt.t, gt.eul', t_k(k))';
        p_opt(:,k) = p_true + cfg.p_std*randn(3,1);
        dq = MsfEkf.axisangle2quat(cfg.th_std*randn(3,1));
        q_opt(:,k) = MsfEkf.quatMul(MsfEkf.eul2quat(eul_true), dq);
    end
    fb.t       = t_k;
    fb.p_opt   = p_opt;
    fb.q_opt   = q_opt;
    fb.enabled = cfg.enabled;
end

function s = setdef(s, f, v)
    if ~isfield(s, f), s.(f) = v; end
end
