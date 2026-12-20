function [q_sol, success] = ikSolver(target_pos, q_init, dh_base)
% IKSOLVER Inverse kinematics solver using numerical optimization.
options = optimoptions('fminunc', 'Algorithm', 'quasi-newton', ...
    'Display', 'off', 'MaxIterations', 400, ...
    'OptimalityTolerance', 1e-6);

% Goal: Minimize distance from End-Effector to Target Position
costFunction = @(q) norm(getEndEffectorPos(q, dh_base) - target_pos)^2;

[q_sol, ~, exitflag] = fminunc(costFunction, q_init, options);

% Verify if we actually reached the target
final_pos = getEndEffectorPos(q_sol, dh_base);
error_dist = norm(final_pos - target_pos);
success = (exitflag > 0) && (error_dist < 0.02);

% Fallback: Multi-start if initial guess fails
if ~success
    for attempt = 1:10
        q_rand = q_init + (rand(1, 4) - 0.5) * 2.0;
        [q_temp, ~, flag] = fminunc(costFunction, q_rand, options);
        if flag > 0 && norm(getEndEffectorPos(q_temp, dh_base) - target_pos) < 0.02
            q_sol = q_temp;
            success = true;
            break;
        end
    end
end
end

function pos = getEndEffectorPos(q, dh_base)
[T_total, ~] = forwardKinematics(q, dh_base);
pos = T_total(1:3, 4);
end