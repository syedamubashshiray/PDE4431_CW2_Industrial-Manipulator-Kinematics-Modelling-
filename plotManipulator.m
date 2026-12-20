function plotManipulator(q, dh_params, obj_status, held_id, floor_objs, shelf_poss)
    % Minimal "Formal Clean" 3D visualization.

    [~, link_transforms] = forwardKinematics(q, dh_params);
    n_links = length(link_transforms);
    X = zeros(n_links, 1); Y = zeros(n_links, 1); Z = zeros(n_links, 1);
    for i = 1:n_links
        T = link_transforms{i};
        X(i) = T(1, 4); Y(i) = T(2, 4); Z(i) = T(3, 4);
    end

    cla; hold on; grid on; axis equal;

    % Theme: Deep Navy background
    bg_color = [0.15, 0.18, 0.22];
    set(gca, 'Color', bg_color, 'GridColor', [0.3, 0.35, 0.4], ...
             'XColor', [0.8, 0.8, 0.8], 'YColor', [0.8, 0.8, 0.8], 'ZColor', [0.8, 0.8, 0.8]);
    set(gcf, 'Color', bg_color);

    xlim([-1.0, 1.0]); ylim([-1.0, 1.0]); zlim([0.0, 1.2]);
    view(3); xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');

    % Minimal floor plane (subtle)
    [Xg, Yg] = meshgrid(-1.0:0.5:1.0, -1.0:0.5:1.0);
    surf(Xg, Yg, zeros(size(Xg)), 'FaceColor', [0.2, 0.25, 0.3], 'EdgeColor', [0.3, 0.35, 0.4], 'FaceAlpha', 0.3);

    % Minimalist Shelves (Muted Pastel)
    shelf_colors = {[0.6, 0.4, 0.4], [0.4, 0.6, 0.4], [0.4, 0.4, 0.6]};
    for s = 1:size(shelf_poss, 1)
        sp = shelf_poss(s, :);
        [Xs, Ys] = meshgrid(sp(1)-0.1:0.2:sp(1)+0.1, sp(2)-0.1:0.2:sp(2)+0.1);
        surf(Xs, Ys, ones(size(Xs))*sp(3), 'FaceColor', shelf_colors{s}, 'EdgeColor', 'none', 'FaceAlpha', 0.8);
    end

    % Manipulator: Bright lines for contrast against Navy
    plot3(X, Y, Z, '-o', 'LineWidth', 3, 'MarkerSize', 6, ...
          'MarkerFaceColor', [1, 1, 1], 'Color', [0.9, 0.9, 0.9]);
    % EE
    plot3(X(end), Y(end), Z(end), 'p', 'MarkerSize', 12, 'MarkerFaceColor', [1, 0.9, 0.6], 'MarkerEdgeColor', 'none');

    hold off;
end
