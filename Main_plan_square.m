task_spec_init;  % Stage 1
[path, info2] = stage2_build_geometric_path(robot, taskSpec);
if ~info2.OK
    warning("Stage 2 feasibility check failed: %s", info2.Message);
end
traj = stage3_timeparam_and_ik(robot, taskSpec, path);
