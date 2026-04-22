classdef MsfEkf < handle
    % MsfEkf  Multi-Sensor Fusion Error-State Kalman Filter (15-state)
    %
    % Nominal state : p(3) v(3) q(4) b_a(3) b_g(3)   -> 16 values
    % Error state   : dp(3) dv(3) dth(3) db_a(3) db_g(3) -> 15 (P is 15x15)
    % Coordinate    : NED (North-East-Down), gravity = [0;0;+9.81]
    %
    % Prediction : IMU (specific force + angular rate)
    % Update     : VO (pose), LiDAR (pose), GPS (position only)
    % Feedback   : Back-end Factor Graph resetFromOptimized()

    properties
        % Nominal state
        p = zeros(3,1)
        v = zeros(3,1)
        q = [1;0;0;0]          % [w x y z]
        b_a = zeros(3,1)
        b_g = zeros(3,1)

        % Error-state covariance
        P = eye(15)

        % Process noise (continuous-time diagonal, applied as Q*dt)
        Q = eye(15)

        % Base measurement noise (adapted per sample)
        R_vo_base    = blkdiag(0.04*eye(3), 0.01*eye(3))   % 6x6  sigma = 0.2m, 0.1rad
        R_lidar_base = blkdiag(0.04*eye(3), 0.01*eye(3))   % 6x6  sigma = 0.2m, 0.1rad
        R_gps_base   = 2.0*eye(3)                           % 3x3  sigma ~= 1.4m

        % Gravity (NED: positive down)
        g_ned = [0; 0; 9.81]

        % Chi-square outlier threshold (loosened; 99.9% for DoF 6 ~ 22.46,
        % DoF 3 ~ 16.27, but we further inflate to absorb transient miscalib)
        chi2_6 = 60.0
        chi2_3 = 30.0

        % Logs
        log_t   = []
        log_p   = []
        log_v   = []
        log_eul = []
        log_Pd  = []
        log_ba  = []
        log_bg  = []
    end

    methods
        function obj = MsfEkf(p0, v0, q0, b_a0, b_g0, P0)
            obj.p = p0(:);
            obj.v = v0(:);
            obj.q = q0(:)/norm(q0);
            obj.b_a = b_a0(:);
            obj.b_g = b_g0(:);
            obj.P = P0;

            % Default process-noise spectral densities
            sig_a  = 0.05;     % accel white noise [m/s^2 / sqrt(Hz)]
            sig_g  = 0.002;    % gyro  white noise [rad/s / sqrt(Hz)]
            sig_ba = 1e-4;     % accel bias random walk
            sig_bg = 1e-5;     % gyro  bias random walk
            obj.Q = blkdiag( ...
                zeros(3), ...
                (sig_a^2)*eye(3), ...
                (sig_g^2)*eye(3), ...
                (sig_ba^2)*eye(3), ...
                (sig_bg^2)*eye(3));
        end

        function predict(obj, a_meas, w_meas, dt)
            % IMU-based prediction
            %   a_meas : specific force in body frame (3x1)
            %   w_meas : angular rate in body frame  (3x1)
            %   dt     : time step [s]

            % Bias correction
            a_b = a_meas(:) - obj.b_a;
            w_b = w_meas(:) - obj.b_g;

            R = MsfEkf.quat2rot(obj.q);

            % World-frame acceleration: a_w = R*f_b + g
            a_w = R*a_b + obj.g_ned;

            % Nominal state integration (midpoint-ish)
            obj.p = obj.p + obj.v*dt + 0.5*a_w*dt^2;
            obj.v = obj.v + a_w*dt;
            dq = MsfEkf.axisangle2quat(w_b*dt);
            obj.q = MsfEkf.quatMul(obj.q, dq);
            obj.q = obj.q/norm(obj.q);

            % Error-state transition Jacobian F (15x15)
            F = eye(15);
            F(1:3,   4:6)   = eye(3)*dt;
            F(4:6,   7:9)   = -R*MsfEkf.skew(a_b)*dt;
            F(4:6,   10:12) = -R*dt;
            F(7:9,   7:9)   = F(7:9,7:9) - MsfEkf.skew(w_b)*dt;
            F(7:9,   13:15) = -eye(3)*dt;

            % Covariance propagation
            obj.P = F*obj.P*F' + obj.Q*dt;
            obj.P = 0.5*(obj.P + obj.P');   % enforce symmetry
        end

        function [accepted, maha2] = updatePose(obj, z_pose, R_meas)
            % 6-DoF pose update.
            %   z_pose : [p(3); q(4)] world-frame pose (7x1)
            %   R_meas : 6x6 measurement noise covariance (position + orientation)

            p_meas = z_pose(1:3);
            q_meas = z_pose(4:7)/norm(z_pose(4:7));

            % Innovation (position + small-angle orientation)
            dp  = p_meas - obj.p;
            qe  = MsfEkf.quatMul(MsfEkf.quatInv(obj.q), q_meas);
            if qe(1) < 0, qe = -qe; end
            dth = 2*qe(2:4);
            y   = [dp; dth];

            % H: position and orientation directly observed
            H = zeros(6,15);
            H(1:3,1:3) = eye(3);
            H(4:6,7:9) = eye(3);

            S = H*obj.P*H' + R_meas + 1e-9*eye(6);   % tiny regularizer
            maha2 = y' * (S \ y);
            if maha2 > obj.chi2_6
                accepted = false;
                return
            end

            K = obj.P*H'/S;
            dx = K*y;
            obj.applyCorrection(dx);

            I_KH = eye(15) - K*H;
            obj.P = I_KH*obj.P*I_KH' + K*R_meas*K';     % Joseph form
            obj.P = 0.5*(obj.P + obj.P');               % enforce symmetry
            accepted = true;
        end

        function [accepted, maha2] = updateGPS(obj, z_pos, R_gps)
            % 3-DoF position update (GPS).
            y = z_pos(:) - obj.p;
            H = zeros(3,15);
            H(1:3,1:3) = eye(3);

            S = H*obj.P*H' + R_gps + 1e-9*eye(3);
            maha2 = y' * (S \ y);
            if maha2 > obj.chi2_3
                accepted = false;
                return
            end
            K = obj.P*H'/S;
            dx = K*y;
            obj.applyCorrection(dx);
            I_KH = eye(15) - K*H;
            obj.P = I_KH*obj.P*I_KH' + K*R_gps*K';
            obj.P = 0.5*(obj.P + obj.P');               % enforce symmetry
            accepted = true;
        end

        function applyCorrection(obj, dx)
            obj.p   = obj.p   + dx(1:3);
            obj.v   = obj.v   + dx(4:6);
            obj.q   = MsfEkf.quatMul(obj.q, MsfEkf.axisangle2quat(dx(7:9)));
            obj.q   = obj.q/norm(obj.q);
            obj.b_a = obj.b_a + dx(10:12);
            obj.b_g = obj.b_g + dx(13:15);
        end

        % ---------- Adaptive R ----------
        function R = adaptiveR_vo(obj, n_match, n_nominal)
            s = max(1.0, n_nominal/max(n_match,1));
            R = obj.R_vo_base * s^2;
        end
        function R = adaptiveR_lidar(obj, icp_fitness)
            s = 1.0 + 10*icp_fitness;
            R = obj.R_lidar_base * s^2;
        end
        function R = adaptiveR_gps(obj, hdop, cn0)
            s_h = max(1.0, hdop/2.0)^2;
            s_c = max(1.0, 40/max(cn0,20))^2;
            R = obj.R_gps_base * s_h * s_c;
        end

        % ---------- Back-end feedback ----------
        function resetFromOptimized(obj, opt_p, opt_q, sigma_p, sigma_th)
            % Apply back-end optimization result as a pseudo-measurement.
            % This preserves covariance PSD by using the normal Joseph-form
            % update machinery (instead of direct P block scaling, which
            % breaks cross-covariance consistency).
            if nargin < 4, sigma_p  = 0.1;  end
            if nargin < 5, sigma_th = 0.02; end
            R_fb = blkdiag(sigma_p^2*eye(3), sigma_th^2*eye(3));
            z    = [opt_p(:); opt_q(:)/norm(opt_q)];
            obj.updatePose(z, R_fb);
        end

        function logStep(obj, t)
            obj.log_t(end+1)       = t;
            obj.log_p(:, end+1)    = obj.p;
            obj.log_v(:, end+1)    = obj.v;
            obj.log_eul(:, end+1)  = MsfEkf.quat2eul(obj.q);
            obj.log_Pd(:, end+1)   = diag(obj.P);
            obj.log_ba(:, end+1)   = obj.b_a;
            obj.log_bg(:, end+1)   = obj.b_g;
        end
    end

    methods(Static)
        function S = skew(v)
            S = [   0  -v(3)  v(2);
                  v(3)    0  -v(1);
                 -v(2)  v(1)    0 ];
        end
        function R = quat2rot(q)
            w=q(1); x=q(2); y=q(3); z=q(4);
            R = [1-2*(y^2+z^2), 2*(x*y-w*z),   2*(x*z+w*y);
                 2*(x*y+w*z),   1-2*(x^2+z^2), 2*(y*z-w*x);
                 2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x^2+y^2)];
        end
        function q = axisangle2quat(v)
            th = norm(v);
            if th < 1e-10
                q = [1; 0.5*v(:)];
                q = q/norm(q);
                return
            end
            axis = v(:)/th;
            q = [cos(th/2); axis*sin(th/2)];
        end
        function qc = quatMul(q1, q2)
            w1=q1(1); x1=q1(2); y1=q1(3); z1=q1(4);
            w2=q2(1); x2=q2(2); y2=q2(3); z2=q2(4);
            qc = [w1*w2 - x1*x2 - y1*y2 - z1*z2;
                  w1*x2 + x1*w2 + y1*z2 - z1*y2;
                  w1*y2 - x1*z2 + y1*w2 + z1*x2;
                  w1*z2 + x1*y2 - y1*x2 + z1*w2];
        end
        function qi = quatInv(q)
            qi = [q(1); -q(2); -q(3); -q(4)] / (q'*q);
        end
        function eul = quat2eul(q)
            % [w x y z] -> [roll; pitch; yaw] (ZYX)
            w=q(1); x=q(2); y=q(3); z=q(4);
            roll  = atan2(2*(w*x + y*z), 1 - 2*(x^2 + y^2));
            pitch = asin(max(-1, min(1, 2*(w*y - z*x))));
            yaw   = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2));
            eul = [roll; pitch; yaw];
        end
        function q = eul2quat(eul)
            r=eul(1); p=eul(2); y=eul(3);
            cr=cos(r/2); sr=sin(r/2);
            cp=cos(p/2); sp=sin(p/2);
            cy=cos(y/2); sy=sin(y/2);
            q = [cr*cp*cy + sr*sp*sy;
                 sr*cp*cy - cr*sp*sy;
                 cr*sp*cy + sr*cp*sy;
                 cr*cp*sy - sr*sp*cy];
        end
    end
end
