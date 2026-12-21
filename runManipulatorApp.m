function runManipulatorApp()
    % RUNMANIPULATORAPP Launches the interactive MATLAB UI for PDE4431 Coursework 2.
    % Theme: Formal Clean (Cool Slate Grey background, minimalist layout).

    dh_base = [
        0, 0.25, 0.0, -pi/2;  % Joint 1
        0, 0.10, 0.0,  0.0;   % Joint 2 (Prismatic d2)
        0, 0.00, 0.35, 0.0;   % Joint 3
        0, 0.00, 0.30, 0.0    % Joint 4
    ];

    floor_objs = [
         0.45,  0.15, 0.0;
         0.50, -0.10, 0.0;
         0.35, -0.35, 0.0
    ];

    shelf_poss = [
         0.30,  0.40, 0.30;  % Shelf 1 (Low)
        -0.30,  0.40, 0.50;  % Shelf 2 (Mid)
         0.40, -0.30, 0.70   % Shelf 3 (High)
    ];

    obj_status = [0, 0, 0];
    held_id = 0;
    q_current = [0, 0, 0, 0];

    % UI Figure with Slate Background
    fig = uifigure('Name', 'PDE4431 Kinematics Simulation', 'Position', [100, 100, 1150, 700], ...
        'Color', [0.27, 0.31, 0.35]);

    % UIAxes for 3D plot
    ax = uiaxes(fig, 'Position', [340, 60, 770, 610]);

    % Status label
    lblStatus = uilabel(fig, 'Position', [340, 20, 770, 30], ...
        'Text', 'Status: Ready. Select preset or run full sequence.', ...
        'FontWeight', 'bold', 'FontSize', 12, 'FontColor', [0.9, 0.9, 0.9]);

    updatePlot = @() plotManipulatorCustom(ax, q_current, dh_base, obj_status, held_id, floor_objs, shelf_poss);
    updatePlot();

    % Control Panel
    panel = uipanel(fig, 'Title', 'Control Panel', 'Position', [20, 20, 300, 650], ...
        'BackgroundColor', [0.22, 0.26, 0.30], 'ForegroundColor', [0.9, 0.9, 0.9], 'FontWeight', 'bold');

    uibutton(panel, 'Position', [20, 580, 260, 30], 'Text', 'Home Position', ...
        'ButtonPushedFcn', @(btn,event) moveToConfig([0, 0, 0, 0], 'Moved to Home'));

    uibutton(panel, 'Position', [20, 540, 260, 30], 'Text', 'Pick Object 1', ...
        'ButtonPushedFcn', @(btn,event) pickObject(1));

    uibutton(panel, 'Position', [20, 500, 260, 30], 'Text', 'Pick Object 2', ...
        'ButtonPushedFcn', @(btn,event) pickObject(2));

    uibutton(panel, 'Position', [20, 460, 260, 30], 'Text', 'Pick Object 3', ...
        'ButtonPushedFcn', @(btn,event) pickObject(3));

    uibutton(panel, 'Position', [20, 420, 260, 30], 'Text', 'Place on Shelf 1', ...
        'ButtonPushedFcn', @(btn,event) placeOnShelf(1));

    uibutton(panel, 'Position', [20, 380, 260, 30], 'Text', 'Place on Shelf 2', ...
        'ButtonPushedFcn', @(btn,event) placeOnShelf(2));

    uibutton(panel, 'Position', [20, 340, 260, 30], 'Text', 'Place on Shelf 3', ...
        'ButtonPushedFcn', @(btn,event) placeOnShelf(3));

    uibutton(panel, 'Position', [20, 280, 260, 40], 'Text', 'Animate Full Sequence', ...
        'BackgroundColor', [0.3, 0.6, 0.4], 'FontColor', [1 1 1], 'FontWeight', 'bold', ...
        'ButtonPushedFcn', @(btn,event) runFullAnimation());

    uibutton(panel, 'Position', [20, 230, 260, 30], 'Text', 'Reset Simulation', ...
        'ButtonPushedFcn', @(btn,event) resetSim());

    % Sliders
    uilabel(panel, 'Position', [20, 195, 260, 20], 'Text', 'Manual Joint Control:', 'FontWeight', 'bold', 'FontColor', [0.9,0.9,0.9]);

    uilabel(panel, 'Position', [20, 165, 80, 20], 'Text', 'Theta 1:', 'FontColor', [0.9,0.9,0.9]);
    sld1 = uislider(panel, 'Position', [100, 175, 160, 3], 'Limits', [-pi, pi], 'Value', 0, ...
        'ValueChangedFcn', @(sld,event) updateManualJoints());

    uilabel(panel, 'Position', [20, 125, 80, 20], 'Text', 'Prismatic d2:', 'FontColor', [0.9,0.9,0.9]);
    sld2 = uislider(panel, 'Position', [100, 135, 160, 3], 'Limits', [0.0, 0.4], 'Value', 0.1, ...
        'ValueChangedFcn', @(sld,event) updateManualJoints());

    uilabel(panel, 'Position', [20, 85, 80, 20], 'Text', 'Theta 3:', 'FontColor', [0.9,0.9,0.9]);
    sld3 = uislider(panel, 'Position', [100, 95, 160, 3], 'Limits', [-pi/2, pi/2], 'Value', 0, ...
        'ValueChangedFcn', @(sld,event) updateManualJoints());

    uilabel(panel, 'Position', [20, 45, 80, 20], 'Text', 'Theta 4:', 'FontColor', [0.9,0.9,0.9]);
    sld4 = uislider(panel, 'Position', [100, 55, 160, 3], 'Limits', [-pi/2, pi/2], 'Value', 0, ...
        'ValueChangedFcn', @(sld,event) updateManualJoints());

    function moveToConfig(q_target, msg)
        [q_traj, ~] = trajectoryPlanner(q_current, q_target, 1.0, 30);
        for k = 1:size(q_traj, 1)
            q_current = q_traj(k, :);
            updatePlot();
            drawnow;
        end
        q_current = q_target;
        updatePlot();
        lblStatus.Text = ['Status: ', msg];
    end

    function pickObject(obj_idx)
        if obj_status(obj_idx) ~= 0, return; end
        target_above = floor_objs(obj_idx, :) + [0, 0, 0.25];
        [q_above, s1] = ikSolver(target_above', q_current, dh_base);
        if ~s1, return; end
        moveToConfig(q_above, sprintf('Approaching Object %d', obj_idx));

        target_floor = floor_objs(obj_idx, :) + [0, 0, 0.05];
        [q_floor, s2] = ikSolver(target_floor', q_current, dh_base);
        if ~s2, return; end
        moveToConfig(q_floor, sprintf('Picking Object %d', obj_idx));

        held_id = obj_idx;
        obj_status(obj_idx) = -1;
        updatePlot();
        moveToConfig(q_above, sprintf('Retracting with Object %d', obj_idx));
    end

    function placeOnShelf(shelf_idx)
        if held_id == 0, return; end
        curr_obj = held_id;
        target_shelf_above = shelf_poss(shelf_idx, :) + [0, 0, 0.20];
        [q_s_above, s1] = ikSolver(target_shelf_above', q_current, dh_base);
        if ~s1, return; end
        moveToConfig(q_s_above, sprintf('Approaching Shelf %d', shelf_idx));

        target_shelf = shelf_poss(shelf_idx, :) + [0, 0, 0.02];
        [q_shelf, s2] = ikSolver(target_shelf', q_current, dh_base);
        if ~s2, return; end
        moveToConfig(q_shelf, sprintf('Placing Object on Shelf %d', shelf_idx));

        obj_status(curr_obj) = shelf_idx;
        held_id = 0;
        updatePlot();
        moveToConfig(q_s_above, 'Retracting from shelf');
    end

    function runFullAnimation()
        resetSim();
        pause(0.5);
        for o = 1:3
            pickObject(o);
            pause(0.3);
            placeOnShelf(o);
            pause(0.3);
        end
        lblStatus.Text = 'Status: Full sequence completed successfully!';
    end

    function resetSim()
        obj_status = [0, 0, 0];
        held_id = 0;
        q_current = [0, 0, 0, 0];
        sld1.Value = 0; sld2.Value = 0.1; sld3.Value = 0; sld4.Value = 0;
        updatePlot();
        lblStatus.Text = 'Status: Simulation reset.';
    end

    function updateManualJoints()
        q_current = [sld1.Value, sld2.Value, sld3.Value, sld4.Value];
        updatePlot();
    end
end

function plotManipulatorCustom(ax, q, dh_params, obj_status, held_id, floor_objs, shelf_poss)
    [~, link_transforms] = forwardKinematics(q, dh_params);
    n_links = length(link_transforms);
    X = zeros(n_links, 1); Y = zeros(n_links, 1); Z = zeros(n_links, 1);
    for i = 1:n_links
        T = link_transforms{i};
        X(i) = T(1, 4); Y(i) = T(2, 4); Z(i) = T(3, 4);
    end

    cla(ax); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
    set(ax, 'Color', [0.27, 0.31, 0.35], 'GridColor', [0.5, 0.5, 0.5], 'XColor', [0.9, 0.9, 0.9], 'YColor', [0.9, 0.9, 0.9], 'ZColor', [0.9, 0.9, 0.9]);

    xlim(ax, [-1.0, 1.0]); ylim(ax, [-1.0, 1.0]); zlim(ax, [0.0, 1.2]);
    view(ax, 3); xlabel(ax, 'X [m]'); ylabel(ax, 'Y [m]'); zlabel(ax, 'Z [m]');
    title(ax, 'PDE4431 Kinematics Simulation - Formal Clean Theme', 'Color', [0.9, 0.9, 0.9]);

    % Floor
    [Xg, Yg] = meshgrid(-1.0:0.5:1.0, -1.0:0.5:1.0);
    surf(ax, Xg, Yg, zeros(size(Xg)), 'FaceColor', [0.35, 0.4, 0.45], 'EdgeColor', [0.5, 0.5, 0.5], 'FaceAlpha', 0.4);

    % Shelves
    shelf_colors = {[0.9, 0.7, 0.7], [0.7, 0.9, 0.7], [0.7, 0.7, 0.9]};
    for s = 1:size(shelf_poss, 1)
        sp = shelf_poss(s, :);
        [Xs, Ys] = meshgrid(sp(1)-0.1:0.2:sp(1)+0.1, sp(2)-0.1:0.2:sp(2)+0.1);
        surf(ax, Xs, Ys, ones(size(Xs))*sp(3), 'FaceColor', shelf_colors{s}, 'EdgeColor', 'none', 'FaceAlpha', 0.9);
        text(ax, sp(1), sp(2), sp(3) + 0.08, sprintf('S%d', s), 'Color', [1 1 1], 'FontSize', 9, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    end

    % Objects
    for o = 1:size(floor_objs, 1)
        op = floor_objs(o, :);
        if obj_status(o) == 0
            plot3(ax, op(1), op(2), 0.02, 's', 'MarkerSize', 10, 'MarkerFaceColor', [1, 0.7, 0.3], 'MarkerEdgeColor', 'none');
        elseif obj_status(o) == -1 && held_id == o
            ee = [X(end); Y(end); Z(end)];
            plot3(ax, ee(1), ee(2), ee(3), 'o', 'MarkerSize', 10, 'MarkerFaceColor', [1, 0.4, 0.4], 'MarkerEdgeColor', 'none');
        elseif obj_status(o) > 0
            sp = shelf_poss(obj_status(o), :);
            plot3(ax, sp(1), sp(2), sp(3) + 0.03, 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0.4, 0.8, 0.8], 'MarkerEdgeColor', 'none');
        end
    end

    % Robot Links
    plot3(ax, X, Y, Z, '-o', 'LineWidth', 4, 'MarkerSize', 8, ...
          'MarkerFaceColor', [0.8, 0.8, 0.8], 'Color', [0.9, 0.9, 0.9]);
    plot3(ax, X(end), Y(end), Z(end), 'p', 'MarkerSize', 14, 'MarkerFaceColor', [1, 0.85, 0.5], 'MarkerEdgeColor', 'none');

    hold(ax, 'off');
end
