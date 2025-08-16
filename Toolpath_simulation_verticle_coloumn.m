
% Load the toolpath data
%Toolpath_data = '/home/rishi/Documents/KUKA_AM_PROJECT/Toolpath_cube.mat';
%load(Toolpath_data); % Ensure this loads the variable correctly
filepath = '/home/rishi/Downloads/3D/model_1.gcode';
Toolpath_data = gCodeReader(filepath, 0.5, 0.5, 1, 1);
% Import the robot model
robot = importrobot('/home/rishi/kuka_experimental/kuka_kr150_support/urdf/kr150_2_macro.xacro');
robot.DataFormat = 'column';

% Step 2: Create the inverse kinematics solver
ik = inverseKinematics('RigidBodyTree', robot);

% Assuming the toolpath data contains positions for the robot to follow
% Adjust based on the actual structure of loaded data
% For example, if Toolpath_data contains a variable named 'positions':
positions = Toolpath_data; % Replace with the actual variable name

% Initial guess for the joint configuration
initialGuess = [0; 0; 0; 0; 0; 0];

% Loop through each position in the toolpath data
for i = 1:size(positions, 1)
    % Create the target pose from the current position
    target_pose = positions(i, :); % Assuming positions are in [x, y, z] format
    %tform = trvec2tform(target_pose); % Convert to transformation matrix
    
    % Define a fixed orientation (e.g., tool pointing down in Z)
    %This was done as part of troubleshooting due to juttering of arm and
    %deviation from expected path
    R = eye(3); % or use rotation matrix like rotx(pi)
    tform = trvec2tform(target_pose) * rotm2tform(R);
    
    % Solve for the joint configuration that achieves the target pose
    [config1, info1] = ik('tool0', tform, [1 1 1 1 1 1], initialGuess);

    % Optionally, visualize or apply the configuration to the robot
    %show(robot, config1); % Uncomment to visualize the robot at the configuration
    show(robot, config1, 'PreservePlot', false);
    drawnow;
    % initialGuess = config1; % Update initial guess for the next iteration
end

plot3(positions(:,1), positions(:,2), positions(:,3), 'r.-');
