function [T_total, link_transforms] = forwardKinematics(q, dh_params)
% FORWARDKINEMATICS Computes overall end-effector pose and all link poses.
n = size(dh_params, 1);
link_transforms = cell(n+1, 1);
link_transforms{1} = eye(4);

T = eye(4);
for i = 1:n
    theta = dh_params(i, 1);
    d     = dh_params(i, 2);
    a     = dh_params(i, 3);
    alpha = dh_params(i, 4);

    % Mapping q variables to D-H parameters
    if i == 1
        theta = theta + q(1);
    elseif i == 2
        d = d + q(2);
    elseif i == 3
        theta = theta + q(3);
    elseif i == 4
        theta = theta + q(4);
    end

    Ai = dhTransform(theta, d, a, alpha);
    T = T * Ai;
    link_transforms{i+1} = T;
end
T_total = T;
end