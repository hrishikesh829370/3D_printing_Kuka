%plot3(traj.CartPos(1,:), traj.CartPos(2,:), traj.CartPos(3,:));
%axis equal;
%grid on;


figure; plot(traj.Time, traj.JointPos'); grid on; xlabel('Time [s]'); ylabel('Joint [rad]'); title('Joint Positions');

figure; plot3(traj.CartPos(1,:), traj.CartPos(2,:), traj.CartPos(3,:)); axis equal; grid on; title('TCP Cartesian Path');

% If you enabled mu_log:
figure; plot(traj.Time, traj.Manipulability); grid on; ylabel('\mu'); xlabel('Time [s]'); title('Manipulability');
