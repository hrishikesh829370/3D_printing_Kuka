robot = importrobot('/home/rishi/kuka_experimental/kuka_kr150_support/urdf/kr150_2_macro.xacro');
robot.DataFormat = 'column';
% Step 2: Create the inverse kinematics solver
ik = inverseKinematics('RigidBodyTree', robot);

% Step 3: Define target poses (example poses)
targetPose1 = [1 0 0 0; 0 1 0 0; 0 0 1 0; 0 0 0 1]; % Pose 1
targetPose2 = [0 1 0 0; 0 0 1 0; -1 0 0 0; 0 0 0 1]; % Pose 2

% Step 4: Set initial guesses for joint configurations
initialGuess = [0; 0; 0; 0; 0; 0]; % Initial guess for the two joints

% Step 5: Calculate joint configurations for each target pose
[config1, info1] = ik('link_2', targetPose1, [1 1 1 1 1 1], initialGuess);
[config2, info2] = ik('link_3', targetPose2, [1 1 1 0 0 0], initialGuess);

% Display results
disp('Joint Configuration for Target Pose 1:');
disp(config1);
disp('Joint Configuration for Target Pose 2:');
disp(config2);

% Visualize the robot in the new configurations
show(robot, config1);
pause(2); % Pause to view the first configuration
show(robot, config2);