
% Specify the path to your .xacro file
xacroFile = '/home/rishi/kuka_experimental/kuka_kr150_support/urdf/kr150_2_macro.xacro';

% Import the robot model as a rigidBodyTree object
robot = importrobot(xacroFile);

% Visualize the robot model
%show(robot);
%bodyNames = {robot.BodyNames};
% Display the names of the robot bodies
%disp(bodyNames);
