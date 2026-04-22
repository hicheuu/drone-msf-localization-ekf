function gt = generateTrajectory(t_vec, mode)
% generateTrajectory  Analytical ground-truth trajectory for drone sim.
%   gt = generateTrajectory(t_vec)              % default figure-8
%   gt = generateTrajectory(t_vec, 'figure8'|'circle'|'hover')
%
% Output gt struct (all row vectors of length N = numel(t_vec)):
%   gt.t        1xN
%   gt.p        3xN  position (NED, m)
%   gt.v        3xN  velocity
%   gt.a_world  3xN  true acceleration in NED
%   gt.eul      3xN  [roll; pitch; yaw]
%   gt.w_body   3xN  body-frame angular rate
%   gt.q        4xN  quaternion [w;x;y;z]
%
% Convention: NED, +Z is down. Altitude is -Z.

    if nargin < 2, mode = 'figure8'; end
    t = t_vec(:)';
    N = numel(t);

    switch lower(mode)
        case 'figure8'
            A = 20;  T = 20;
            w1 = 2*pi/T;   w2 = 4*pi/T;
            x  =  A*sin(w1*t);
            y  =  A*sin(w2*t)/2;
            z  = -5 + 2*sin(w1*t);              % altitude oscillates
            vx =  A*w1*cos(w1*t);
            vy =  A*w2*cos(w2*t)/2;
            vz =  2*w1*cos(w1*t);
            ax = -A*w1^2*sin(w1*t);
            ay = -A*w2^2*sin(w2*t)/2;
            az = -2*w1^2*sin(w1*t);

        case 'circle'
            A = 15;  T = 15;
            w = 2*pi/T;
            x  =  A*cos(w*t);
            y  =  A*sin(w*t);
            z  = -5*ones(1,N);
            vx = -A*w*sin(w*t);
            vy =  A*w*cos(w*t);
            vz =  zeros(1,N);
            ax = -A*w^2*cos(w*t);
            ay = -A*w^2*sin(w*t);
            az =  zeros(1,N);

        case 'hover'
            x = zeros(1,N); y = zeros(1,N); z = -5*ones(1,N);
            vx = zeros(1,N); vy = zeros(1,N); vz = zeros(1,N);
            ax = zeros(1,N); ay = zeros(1,N); az = zeros(1,N);

        otherwise
            error('Unknown trajectory mode: %s', mode);
    end

    % Orientation: yaw aligned with velocity direction (simplification)
    yaw = atan2(vy, vx);
    % Unwrap to avoid jumps
    yaw = unwrap(yaw);
    pitch = zeros(1,N);
    roll  = zeros(1,N);

    % Body-frame angular rate (approx): wz = d yaw / dt, wx=wy=0
    dt_vec = [t(2)-t(1), diff(t)];
    wz = gradient(yaw, t);
    wx = zeros(1,N);
    wy = zeros(1,N);

    % Quaternion for each time step
    q = zeros(4,N);
    for k = 1:N
        q(:,k) = MsfEkf.eul2quat([roll(k); pitch(k); yaw(k)]);
    end

    gt.t       = t;
    gt.p       = [x; y; z];
    gt.v       = [vx; vy; vz];
    gt.a_world = [ax; ay; az];
    gt.eul     = [roll; pitch; yaw];
    gt.w_body  = [wx; wy; wz];
    gt.q       = q;
    gt.dt      = dt_vec;
end
