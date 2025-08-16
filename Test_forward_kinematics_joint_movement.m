%% The tool moved by 90 deg



% Import the robot model from the URDF file
robot = importrobot('/home/rishi/kuka_experimental/kuka_kr150_support/urdf/kr150_2_macro.xacro');

% Specify the tool name (replace with your actual tool link name)
toolName = 'tool0';  % Replace with the actual tool link name

% Get the home configuration
config = homeConfiguration(robot);

% Display the initial transformation matrix for the tool
T_initial = getTransform(robot, config, toolName);
disp('Initial Transformation Matrix for Tool:');
disp(T_initial);

% Set new joint configurations to move the tool
% Example: Adjust joint positions (modify as needed)
config(1).JointPosition = 0;  % Set joint 1
config(2).JointPosition = 0; % Set joint 2
config(3).JointPosition = 0;
config(4).JointPosition = 0;
config(5).JointPosition = pi/2; %the tool
% Add more joint configurations as needed

% Get the transformation matrix for the tool after moving
T_new = getTransform(robot, config, toolName);
disp('New Transformation Matrix for Tool:');
disp(T_new);

% Visualize the robot in the new configuration
show(robot, config);