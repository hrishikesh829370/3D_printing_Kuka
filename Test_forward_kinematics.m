%%The Transformation matrix is found


% Import the robot model from the URDF file
   robot = importrobot('/home/rishi/kuka_experimental/kuka_kr150_support/urdf/kr150_2_macro.xacro');

   % Specify the tool name (replace with your actual tool link name)
   toolName = 'tool0';  % Replace with the actual tool link name

   % Get the home configuration
   config = homeConfiguration(robot);

   % Get the transformation matrix for the tool
   T = getTransform(robot, config, toolName);

   % Display the transformation matrix
   disp('Transformation Matrix for Tool:');
   disp(T);

   % Visualize the robot
   show(robot, config);