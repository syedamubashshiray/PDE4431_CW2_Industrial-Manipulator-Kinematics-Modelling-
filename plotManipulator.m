function plotManipulator(ax, q, dh_params, obj_status, held_id, floor_objs, shelf_poss) %#ok<INUSL>
% PLOTMANIPULATOR Draws the shelves, boxes, arm and gripper.
[~, links] = forwardKinematics(q, dh_params);
P = zeros(numel(links), 3);
for i = 1:numel(links)
    P(i, :) = links{i}(1:3, 4)';
end
ee = P(end, :);

cla(ax); hold(ax, 'on'); grid(ax, 'on');
disableDefaultInteractivity(ax);   % stops accidental zooming
set(ax, 'Color', [0.27 0.31 0.35], 'GridColor', [0.5 0.5 0.5], ...
    'XColor', [0.9 0.9 0.9], 'YColor', [0.9 0.9 0.9], 'ZColor', [0.9 0.9 0.9]);
axis(ax, 'equal');
xlim(ax, [-0.6 0.7]); ylim(ax, [-0.6 0.7]); zlim(ax, [0 1.0]);
view(ax, 3);
xlabel(ax, 'X [m]'); ylabel(ax, 'Y [m]'); zlabel(ax, 'Z [m]');
title(ax, 'PDE4431 Industrial Manipulator-Kinematics Modelling', 'Color', [0.9 0.9 0.9]);

% Shelves
colors = [0.9 0.7 0.7; 0.7 0.9 0.7; 0.7 0.7 0.9];
for s = 1:size(shelf_poss, 1)
    sp = shelf_poss(s, :);
    patch(ax, sp(1) + [-0.1 0.1 0.1 -0.1], sp(2) + [-0.1 -0.1 0.1 0.1], ...
        sp(3)*[1 1 1 1], colors(s, :), 'FaceAlpha', 0.8);
    text(ax, sp(1) + 0.1, sp(2) + 0.1, sp(3) + 0.03, sprintf('S%d', s), 'Color', [1 1 1]);
end

% Robot arm
plot3(ax, P(:,1), P(:,2), P(:,3), '-o', 'LineWidth', 4, 'MarkerSize', 7, ...
    'Color', [0.9 0.9 0.9], 'MarkerFaceColor', [0.7 0.7 0.7]);

% Prismatic joint: fixed sleeve with a rod sliding out of it
d = norm(P(3,:) - P(2,:));
u = (P(3,:) - P(2,:))/d;
sleeve = P(2,:) + 0.06*u;
plot3(ax, [sleeve(1) P(3,1)], [sleeve(2) P(3,2)], [sleeve(3) P(3,3)], ...
    'Color', [1 0.3 0.3], 'LineWidth', 4);
plot3(ax, [P(2,1) sleeve(1)], [P(2,2) sleeve(2)], [P(2,3) sleeve(3)], ...
    'Color', [0.7 0.1 0.1], 'LineWidth', 12);
text(ax, P(3,1), P(3,2), P(3,3) - 0.05, sprintf('Prismatic d2 = %.2f m', d), ...
    'Color', [1 0.6 0.6], 'FontWeight', 'bold');

% Gripper: two jaws hanging below the end effector
heading = atan2(ee(2), ee(1));
side = [-sin(heading), cos(heading), 0];
if held_id > 0
    gap = 0.030;   % closed on the box
else
    gap = 0.045;   % open
end
palm = ee - [0 0 0.008];
drawLine(ax, ee, palm);
drawLine(ax, palm - gap*side, palm + gap*side);
for k = [-1 1]
    top = palm + k*gap*side;
    drawLine(ax, top, top - [0 0 0.047]);
end

% Boxes
for o = 1:size(floor_objs, 1)
    if obj_status(o) == -1          % held between the jaws
        c = ee - [0 0 0.035];
    elseif obj_status(o) > 0        % on a shelf
        c = shelf_poss(obj_status(o), :) + [0 0 0.025];
    else                            % on the floor
        c = floor_objs(o, :) + [0 0 0.025];
    end
    drawBox(ax, c, 0.025, atan2(c(2), c(1)));
end
hold(ax, 'off');
end

function drawLine(ax, a, b)
plot3(ax, [a(1) b(1)], [a(2) b(2)], [a(3) b(3)], ...
    'Color', [0.1 0.8 0.9], 'LineWidth', 3);
end

function drawBox(ax, c, h, angle)
V = h*[-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1];
R = [cos(angle) -sin(angle) 0; sin(angle) cos(angle) 0; 0 0 1];
V = V*R' + c;
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', [1 0.7 0.3], 'EdgeColor', [0.4 0.25 0.1]);
end
