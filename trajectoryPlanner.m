function [q_traj, t_vec] = trajectoryPlanner(q_start, q_end, duration, fps)
% TRAJECTORYPLANNER Generates smooth joint-space trajectory (Quintic).
num_steps = max(2, round(duration * fps));
t_vec = linspace(0, duration, num_steps)';
num_joints = length(q_start);
q_traj = zeros(num_steps, num_joints);

T = duration;
for j = 1:num_joints
    s0 = q_start(j);
    sf = q_end(j);

    % Quintic coefficients for zero vel/acc at start and end
    a0 = s0;
    a1 = 0;
    a2 = 0;
    a3 = 10 * (sf - s0) / (T^3);
    a4 = -15 * (sf - s0) / (T^4);
    a5 = 6 * (sf - s0) / (T^5);

    q_traj(:, j) = a0 + a1*t_vec + a2*(t_vec.^2) + a3*(t_vec.^3) + a4*(t_vec.^4) + a5*(t_vec.^5);
end
end