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
    % Theme: Cool Slate Grey background
    set(gca, 'Color', [0.27, 0.31, 0.35], 'GridColor', [0.5, 0.5, 0.5], 'TextColor', [0.9, 0.9, 0.9]);
    set(gcf, 'Color', [0.27, 0.31, 0.35]);

    xlim([-1.0, 1.0]); ylim([-1.0, 1.0]); zlim([0.0, 1.2]);
    view(3); xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');

    % Minimal floor plane (soft grey)
    [Xg, Yg] = meshgrid(-1.0:0.5:1.0, -1.0:0.5:1.0);
    surf(Xg, Yg, zeros(size(Xg)), 'FaceColor', [0.35, 0.4, 0.45], 'EdgeColor', [0.5, 0.5, 0.5], 'FaceAlpha', 0.4);

    % Minimalist Shelves (Pastel)
    shelf_colors = {[0.9, 0.7, 0.7], [0.7, 0.9, 0.7], [0.7, 0.7, 0.9]};
    for s = 1:size(shelf_poss, 1)
        sp = shelf_poss(s, :);
        [Xs, Ys] = meshgrid(sp(1)-0.1:0.2:sp(1)+0.1, sp(2)-0.1:0.2:sp(2)+0.1);
        surf(Xs, Ys, ones(size(Xs))*sp(3), 'FaceColor', shelf_colors{s}, 'EdgeColor', 'none', 'FaceAlpha', 0.9);
    end

    % Manipulator: Sleek lines (Titanium joints, Charcoal links)
    plot3(X, Y, Z, '-o', 'LineWidth', 4, 'MarkerSize', 8, ...
          'MarkerFaceColor', [0.8, 0.8, 0.8], 'Color', [0.9, 0.9, 0.9]);
    % EE
    plot3(X(end), Y(end), Z(end), 'p', 'MarkerSize', 14, 'MarkerFaceColor', [1, 0.85, 0.5], 'MarkerEdgeColor', 'none');

    hold off;
end
