figure;
show(robot, traj.JointPos(:,1), 'PreservePlot', false);
for i = 1:length(traj.Time)
    show(robot, traj.JointPos(:,i), 'PreservePlot', false);
    drawnow;
end
