function [q_sol, success] = ikSolver(target_pos, q_guess, dh_base)
target_pos = target_pos(:)';
z_min = 0.02;

% Sensible bounds: [theta1, d2, theta3, theta4]
lb = [-pi, -0.15, -pi, -pi];
ub = [ pi,  0.40,  pi,  pi];
q0 = min(max(q_guess(:)', lb), ub);

obj_fun = @(q) ikCost(q, target_pos, dh_base, z_min);

if exist('fmincon', 'file') == 2
    opts = optimoptions('fmincon', 'Display', 'off', ...
        'Algorithm', 'sqp', 'MaxIterations', 200);
    [q_sol, fval] = fmincon(obj_fun, q0, [], [], [], [], lb, ub, [], opts);
    success = (norm(calculateEE(q_sol, dh_base) - target_pos) < 0.02) && minLinkZ(q_sol, dh_base) >= 0.0;

    if ~success
        rng(42);
        for k = 1:8
            q_try = lb + rand(1, 4) .* (ub - lb);
            [q_cand, ~] = fmincon(obj_fun, q_try, [], [], [], [], lb, ub, [], opts);
            if norm(calculateEE(q_cand, dh_base) - target_pos) < 0.02 && minLinkZ(q_cand, dh_base) >= 0.0
                q_sol = q_cand;
                success = true;
                break;
            end
        end
    end
else
    opts = optimoptions('fminunc', 'Display', 'off', 'Algorithm', 'quasi-newton');
    [q_sol, ~] = fminunc(obj_fun, q0, opts);
    q_sol = min(max(q_sol, lb), ub);
    success = norm(calculateEE(q_sol, dh_base) - target_pos) < 0.02;
end
end

function cost = ikCost(q, target_pos, dh_base, z_min)
[T, links] = forwardKinematics(q, dh_base);
pos_err = norm(T(1:3, 4)' - target_pos);

floor_pen = 0;
for i = 2:numel(links)
    zi = links{i}(3, 4);
    if zi < z_min
        floor_pen = floor_pen + 100 * (z_min - zi)^2 + 10 * (z_min - zi);
    end
end
cost = pos_err + floor_pen;
end

function z_min_val = minLinkZ(q, dh_base)
[~, links] = forwardKinematics(q, dh_base);
zs = cellfun(@(T) T(3, 4), links(2:end));
z_min_val = min(zs);
end

function pos = calculateEE(q, dh_base)
[T, ~] = forwardKinematics(q, dh_base);
pos = T(1:3, 4)';
end