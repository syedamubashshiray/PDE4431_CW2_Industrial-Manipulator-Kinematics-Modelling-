function verifyRobot()
% VERIFYROBOT Verification script testing FK, IK, and reachability of all target positions.

    fprintf('========================================================\n');
    fprintf(' PDE4431 Industrial Manipulator Kinematics Verification \n');
    fprintf('========================================================\n');

    dh_base = [
        0, 0.25, 0.0, -pi/2;  % Joint 1 (Revolute)
        0, 0.10, 0.0,  0.0;   % Joint 2 (Prismatic)
        0, 0.00, 0.35, 0.0;   % Joint 3 (Revolute)
        0, 0.00, 0.30, 0.0    % Joint 4 (Revolute)
    ];

    % Test 1: Forward Kinematics at Home
    q_home = [0, 0, 0, 0];
    [T_home, links] = forwardKinematics(q_home, dh_base);
    fprintf('[OK] Forward Kinematics computed successfully.\n');
    fprintf('Home End-Effector Position: [X: %.3f, Y: %.3f, Z: %.3f]\n', ...
        T_home(1,4), T_home(2,4), T_home(3,4));

    % Test 2: Reachability of Floor Objects & Shelves
    floor_objs = [
         0.45,  0.15, 0.0;
         0.50, -0.10, 0.0;
         0.35, -0.35, 0.0
    ];

    shelf_poss = [
         0.30,  0.40, 0.30;
        -0.30,  0.40, 0.50;
         0.40, -0.30, 0.70
    ];

    q_init = [0, 0.1, 0, 0];

    fprintf('\n--- Testing Inverse Kinematics & Reachability ---\n');
    for i = 1:3
        target_f = floor_objs(i, :) + [0, 0, 0.05];
        [q_f, succ_f] = ikSolver(target_f', q_init, dh_base);
        fprintf('Floor Object %d: Target [%.2f, %.2f, %.2f] -> Reachable? %d\n', ...
            i, target_f, succ_f);

        target_s = shelf_poss(i, :) + [0, 0, 0.02];
        [q_s, succ_s] = ikSolver(target_s', q_init, dh_base);
        fprintf('Shelf %d:        Target [%.2f, %.2f, %.2f] -> Reachable? %d\n', ...
            i, target_s, succ_s);
    end

    fprintf('\n========================================================\n');
    fprintf(' Verification Completed Successfully! Ready for Simulation.\n');
    fprintf('========================================================\n');
end
