%% task_spec_init.m
% Initializes robot model and a complete taskSpec for square-path planning.
% Assumes the KR150-2 URDF/Xacro defines 'tool0' as EE (flange->tool0: R_y(90deg)).

%% Robot import
robot = importrobot('/home/rishi/kuka_experimental/kuka_kr150_support/urdf/kr150_2_macro.xacro');
robot.DataFormat = 'column';
robot.Gravity = [0 0 -9.81];   % harmless for kinematics; useful later

%% --- Task geometry (square on plane z) ---
L  = 0.15;                            % side length [m]
z  = 0.25;                            % plane height [m]
startCorner = [-L/2, -L/2, z];        % [x y z] in work-object frame (see T_base_workObject)
direction   = 'counter-clockwise';    % or 'clockwise'
tcpOrientation = [1 0 0 0];           % desired TCP quaternion in BASE frame [w x y z]

%% --- End-effector and frames (per URDF) ---
% EE link/name (use tool0 from the URDF; verify presence)
if any(strcmp(robot.BodyNames,'tool0'))
    EEName = 'tool0';
else
    EEName = robot.BodyNames{end};  % fallback to last body if custom model
end

% The URDF already fixes flange->tool0 = Ry(+90deg). We store it for clarity:
ToolFixedTform = axang2tform([0 1 0 pi/2]);   % not applied manually to IK target

% Optional nozzle TCP offset from tool0 (e.g., extruder length). Set to zero for now.
TCPOffset = [0; 0; 0.00];   % meters, expressed in tool0 frame

% Work-object pose wrt base (calibration). Identity for now.
T_base_workObject = eye(4);

%% --- Joint limits (position) from imported model ---
jointNames  = {};
jointPosLim = [];   % Nx2 [q_min q_max]

for i = 1:robot.NumBodies
    j = robot.Bodies{i}.Joint;
    if any(strcmp(j.Type, {'revolute','prismatic'}))
        lim = j.PositionLimits;
        if isempty(lim)
            % Conservative defaults if URDF omits limits
            lim = strcmp(j.Type,'revolute') * [-pi, pi] + strcmp(j.Type,'prismatic') * [-inf, inf];
        end
        jointNames{end+1} = j.Name;           %#ok<AGROW>
        jointPosLim(end+1, :) = lim;          %#ok<AGROW>
    end
end

%% --- Joint velocity limits (rad/s) from the URDF text you provided ---
% a1 110, a2 110, a3 100, a4 170, a5 170, a6 238 (deg/s) -> rad/s
jointVelLim = (pi/180) * [110; 110; 100; 170; 170; 238];

% Sanity check: size matches number of movable joints
if numel(jointVelLim) ~= size(jointPosLim,1)
    warning('Size mismatch: jointVelLim(%d) vs jointPosLim(%d). Verify mapping.', ...
            numel(jointVelLim), size(jointPosLim,1));
end

%% --- Cartesian motion constraints & trajectory shaping ---
v_max = 0.06;              % TCP nominal max speed [m/s]
a_max = 1.00;              % TCP nominal max accel [m/s^2]
cornerPolicy = 'stop-and-go';   % 'stop-and-go' or 'blend'
blendRadius  = 0.00;            % m (used only if 'blend')

SampleTime   = 0.02;       % s, planning/IK update rate (50 Hz)

% IK tuning: [x y z roll pitch yaw]
IKWeights    = [1 1 1 5 5 5];
q_nom        = zeros(size(jointPosLim,1),1);  % nominal posture (for future nullspace bias)
PostureWeights = 0.1 * ones(size(jointPosLim,1),1);

%% --- Workspace/safety (optional now, useful later) ---
WorkspaceBox = [-2  2;   % X min/max [m]
                -2  2;   % Y min/max [m]
                0   2];  % Z min/max [m]
SafetyMargin = 0.02;     % [m] keep path away from box boundaries

%% --- Package everything in taskSpec ---
taskSpec = struct( ...
    'SideLength',          L, ...
    'PlaneHeight',         z, ...
    'StartCorner',         startCorner, ...
    'Direction',           direction, ...
    'TCPOrientation',      tcpOrientation, ...     % desired TCP attitude (base frame)
    'EEName',              EEName, ...
    'ToolFixedTform',      ToolFixedTform, ...
    'TCPOffset',           TCPOffset, ...
    'T_base_workObject',   T_base_workObject, ...
    'JointNames',          {jointNames}, ...
    'JointLimits',         jointPosLim, ...
    'JointVelLimits',      jointVelLim, ...
    'MaxVelocity',         v_max, ...
    'MaxAcceleration',     a_max, ...
    'CornerPolicy',        cornerPolicy, ...
    'BlendRadius',         blendRadius, ...
    'SampleTime',          SampleTime, ...
    'IKWeights',           IKWeights, ...
    'q_nom',               q_nom, ...
    'PostureWeights',      PostureWeights, ...
    'WorkspaceBox',        WorkspaceBox, ...
    'SafetyMargin',        SafetyMargin);

%% --- Display summary ---
disp(taskSpec);
fprintf('Robot EE: %s | Movable joints: %d | SampleTime: %.3f s\n', ...
        taskSpec.EEName, size(taskSpec.JointLimits,1), taskSpec.SampleTime);
