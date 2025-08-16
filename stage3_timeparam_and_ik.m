function traj = stage3_timeparam_and_ik(robot, taskSpec, path)
% STAGE3_TIMEPARAM_AND_IK (patched: DLS IK with posture continuity)
% R2025a-compatible, per-segment time-parameterization + singularity-robust IK.

    % ---------------- Unpack ----------------
    P_wp  = path.WaypointsBase;                  % 3xK (base frame)
    K     = path.K;
    Ts    = taskSpec.SampleTime;                 % [s]
    Vb    = max(taskSpec.MaxVelocity, 1e-6);     % avoid div-by-zero

    % ---------------- Segment timing ----------------
    segVec      = diff(P_wp,1,2);                % 3x(K-1)
    segLen      = vecnorm(segVec, 2, 1);         % 1x(K-1)
    segTime_nom = segLen / Vb;
    inflateFactor = 1.5;                         % middle-of-bounds (LSPB)
    segTime     = max(segTime_nom*inflateFactor, max(Ts,1e-6));

    % ---------------- Per-segment trapezoids ----------------
    Xb_all = []; Xbdot_all = []; t_all = []; t_off = 0;
    for s = 1:(K-1)
        W    = [P_wp(:,s) P_wp(:,s+1)];          % 3x2
        tf   = segTime(s);
        Nseg = max(3, round(tf/Ts)+1);

        [q, qd, ~, tvec] = trapveltraj(W, Nseg, 'EndTime', tf);

        if s > 1
            q    = q(:,2:end);
            qd   = qd(:,2:end);
            tvec = tvec(2:end) + t_off;
        else
            tvec = tvec + t_off;
        end
        Xb_all    = [Xb_all, q];
        Xbdot_all = [Xbdot_all, qd];
        t_all     = [t_all, tvec];
        t_off     = t_off + tf;
    end

    % ---------------- Desired TCP & EE poses ----------------
    N    = size(Xb_all,2);
    Rtcp = quat2rotm(path.TCPQuatBase);
    T_TCP = repmat(eye(4),1,1,N);
    for i = 1:N
        T = eye(4);
        T(1:3,1:3) = Rtcp;
        T(1:3,4)   = Xb_all(:,i);
        T_TCP(:,:,i) = T;
    end
    tcpOff = taskSpec.TCPOffset(:);
    T_tool0_TCP_inv       = eye(4);
    T_tool0_TCP_inv(1:3,4)= -tcpOff;

    T_EE = repmat(eye(4),1,1,N);
    for i = 1:N
        T_EE(:,:,i) = T_TCP(:,:,i) * T_tool0_TCP_inv;   % base->tool0
    end

    % ---------------- DLS IK with posture continuity ----------------
    robot.DataFormat = 'column';
    EE     = taskSpec.EEName;
    q      = homeConfiguration(robot); q = q(:);
    Jd     = numel(q);
    Jlim   = taskSpec.JointLimits;
    Vlim   = max(1e-6, taskSpec.JointVelLimits(:));     % rad/s
    Wp     = diag( max(1e-4, taskSpec.PostureWeights(:)) ); % posture weights
    lambda0 = 1e-3;                                     % nominal damping

    Q = zeros(Jd, N);
    mu_log  = zeros(1,N);                               % (optional diagnostics)

    for i = 1:N
        % FK & Jacobian
        Tcur = getTransform(robot, q, EE);              % 4x4
        J    = geometricJacobian(robot, q, EE);         % 6xJ

        % Pose error e = [dp; w] (so(3) log)
        Rd = T_EE(1:3,1:3,i);   pd = T_EE(1:3,4,i);
        Rc = Tcur(1:3,1:3);     pc = Tcur(1:3,4);
        dp = pd - pc;
        Rerr = Rc.'*Rd;
        tr  = max(-1,min(1,(trace(Rerr)-1)/2));
        theta = acos(tr);
        if theta < 1e-9
            w = [0;0;0];
        else
            w = (theta/(2*sin(theta))) * [Rerr(3,2)-Rerr(2,3);
                                          Rerr(1,3)-Rerr(3,1);
                                          Rerr(2,1)-Rerr(1,2)];
        end
        e = [dp; w];                                    % 6x1

        % Manipulability (via SVD) -> adaptive damping
        s = svd(J, 'econ'); 
        mu = prod(s); mu_log(i) = mu;
        lambda = lambda0;
        if mu < 1e-3, lambda = 1e-2; end
        if mu < 1e-5, lambda = 5e-2; end

        % (Optional) relax orientation near singularities
        if mu < 1e-5
            e(4:6) = 0.5*e(4:6);
        end

        % DLS task update
        A = (J*J.') + (lambda^2)*eye(6);
        dq_task = J.' * (A \ e);

        % Null-space posture bias toward previous solution
        q_prev = Q(:,max(i-1,1));
        Nproj  = eye(Jd) - J.'*(A\J);
        dq_post = Nproj * (Wp * (q_prev - q));

        % Combine and clamp by joint velocity limits
        dq = dq_task + dq_post;
        dq_step_max = Vlim * Ts;                         % per-sample bounds
        scale = min(1, min(dq_step_max ./ max(abs(dq),1e-12)));
        dq = dq * scale;

        % Update & unwrap to nearest equivalent angle wrt previous
        q_new = q + dq;
        q_unwrapped = q_new;
        for j = 1:Jd
            k = round((q_prev(j) - q_new(j)) / (2*pi)); % nearest by ±2π
            q_unwrapped(j) = q_new(j) + 2*pi*k;
        end
        % Enforce position limits
        q = min(max(q_unwrapped, Jlim(:,1)), Jlim(:,2));

        Q(:,i) = q;
    end

    % ---------------- Pack outputs ----------------
    traj = struct();
    traj.Time        = t_all;
    traj.CartPos     = Xb_all;
    traj.CartVel     = Xbdot_all;
    traj.T_EE        = T_EE;
    traj.JointPos    = Q;
    traj.JointVel    = [zeros(Jd,1), diff(Q,1,2)/Ts];
    traj.Info        = sprintf('Stage 3 (DLS IK) complete. Segments: %d, Samples: %d', K-1, N);
    % Optional diagnostics (uncomment to export)
    traj.Manipulability = mu_log;
end
