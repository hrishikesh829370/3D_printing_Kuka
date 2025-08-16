function [path, info] = stage2_build_geometric_path(robot, taskSpec)
% STAGE2_BUILD_GEOMETRIC_PATH
% Build square waypoints (work-object & base frames) and do IK feasibility at vertices.
%
% Inputs:
%   robot     - rigidBodyTree (DataFormat='column')
%   taskSpec  - struct from task_spec_init.m
%
% Outputs:
%   path.WaypointsWO    - 3xK waypoints in work-object frame
%   path.WaypointsBase  - 3xK waypoints in base frame
%   path.TCPQuatBase    - 1x4 quaternion [w x y z] for TCP (constant)
%   path.T_EE_vertices  - 4x4xK desired EE (tool0) poses at the vertices
%   path.K              - number of waypoints (includes closure)
%   info.OK             - boolean feasibility result
%   info.Message        - text summary (which vertex failed, if any)

% --- Unpack taskSpec
L     = taskSpec.SideLength;
z     = taskSpec.PlaneHeight;
start = taskSpec.StartCorner(:).';
dir   = taskSpec.Direction;
qTCP  = taskSpec.TCPOrientation;           % [w x y z]
Tbw   = taskSpec.T_base_workObject;
EE    = taskSpec.EEName;
tcpOff= taskSpec.TCPOffset(:);              % [dx dy dz] (tool0 frame)

% --- Base square (work-object frame)
C = [-L/2 -L/2 z;
      L/2 -L/2 z;
      L/2  L/2 z;
     -L/2  L/2 z];

% Rotate start index to nearest to StartCorner
[~,idx] = min(vecnorm(C - start,2,2));
C = C([idx:4 1:idx-1],:);

% Direction handling
if strcmpi(dir,'counter-clockwise')
    order = 1:4;
else
    order = [1 4 3 2];
end
P_wo = C(order,:).';          % 3x4
P_wo = [P_wo, P_wo(:,1)];     % close loop -> 3xK
K = size(P_wo,2);

% --- Transform to base frame
P_b = zeros(3,K);
for k = 1:K
    P_b(:,k) = Tbw(1:3,1:3)*P_wo(:,k) + Tbw(1:3,4);
end

% --- Build desired TCP poses at vertices (constant orientation)
Rtcp  = quat2rotm(qTCP);
T_TCP = repmat(eye(4),1,1,K);
for k = 1:K
    T = eye(4);
    T(1:3,1:3) = Rtcp;
    T(1:3,4)   = P_b(:,k);
    T_TCP(:,:,k) = T;
end

% --- Convert desired TCP -> desired EE (tool0) using TCPOffset
T_tool0_TCP_inv = eye(4); 
T_tool0_TCP_inv(1:3,4) = -tcpOff;
T_EE = repmat(eye(4),1,1,K);
for k = 1:K
    T_EE(:,:,k) = T_TCP(:,:,k) * T_tool0_TCP_inv;  % T_base^tool0
end

% --- IK feasibility at vertices
robot.DataFormat = 'column';
ik = inverseKinematics('RigidBodyTree', robot);
w  = taskSpec.IKWeights;              % [x y z r p y]

q0 = homeConfiguration(robot);        
q0 = q0(:);

okFlag = true;
msg    = "OK";

for k = 1:K
    [qk, ikInfo] = ik(EE, T_EE(:,:,k), w, q0);

    % Fail flag initial state
    failFlag = false;

    % Empty or NaN check
    if isempty(qk) || any(~isfinite(qk))
        failFlag = true;
    end

    % Check ExitFlag if present
    if isfield(ikInfo,'ExitFlag')
        if isnumeric(ikInfo.ExitFlag) && isscalar(ikInfo.ExitFlag)
            if ikInfo.ExitFlag <= 0
                failFlag = true;
            end
        end
    % Otherwise check Status if present
    elseif isfield(ikInfo,'Status')
        if isnumeric(ikInfo.Status) && isscalar(ikInfo.Status)
            if ikInfo.Status < 0
                failFlag = true;
            end
        elseif ischar(ikInfo.Status) || isstring(ikInfo.Status)
            if ~strcmpi(string(ikInfo.Status), 'success')
                failFlag = true;
            end
        end
    end

    % Fail reaction
    if failFlag
        okFlag = false;
        msg = sprintf('IK infeasible at vertex %d of the closed path.', k);
        break;
    end

    % Optional clamp to limits
    qk = min(max(qk, taskSpec.JointLimits(:,1)), taskSpec.JointLimits(:,2));
end

% --- Package outputs
path = struct();
path.WaypointsWO    = P_wo;
path.WaypointsBase  = P_b;
path.TCPQuatBase    = qTCP;
path.T_EE_vertices  = T_EE;
path.K              = K;

info = struct('OK', okFlag, 'Message', msg);
end
