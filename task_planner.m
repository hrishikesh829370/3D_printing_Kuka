robot = importrobot('/home/rishi/kuka_experimental/kuka_kr150_support/urdf/kr150_2_macro.xacro');


% Define coordinate frames
%baseFrame = rigidBodyFrame('base', 'world'); % Base frame
%toolFrame = rigidBodyFrame('tool', 'base'); % Tool frame (TCP/nozzle)
%workObjectFrame = rigidBodyFrame('workObject', 'base'); % Work object frame

% Define the task specification
L = 0.15; % Side length in meters
z = 0.25; % Plane height in meters
startCorner = [-L/2, -L/2, z]; % Start corner coordinates
direction = 'counter-clockwise'; % Direction of movement
tcpOrientation = [0, 0, -1, 0]; % Fixed quaternion for TCP orientation

% Define constraints
jointLimits = robot.Bodies{1}.JointPositionLimits; % Joint limits from URDF
v_max = 0.06; % Max TCP velocity in m/s
a_max = 1.0; % Max TCP acceleration in m/s²
cornerPolicy = 'stop-and-go'; % Corner policy

% Create the task specification struct
taskSpec = struct('SideLength', L, ...
                  'PlaneHeight', z, ...
                  'StartCorner', startCorner, ...
                  'Direction', direction, ...
                  'TCPOrientation', tcpOrientation, ...
                  'JointLimits', jointLimits, ...
                  'MaxVelocity', v_max, ...
                  'MaxAcceleration', a_max, ...
                  'CornerPolicy', cornerPolicy);

% Display the task specification
disp(taskSpec);