classdef ManipulatorApp < handle
    properties
        DH_Base
        Floor_Objs
        Shelf_Poss
        Obj_Status
        Held_ID
        Q_Current
        Tip
        Home_Tip
        IsAnimating
        lblStatus
        panel
        fig
        ax
        dhTable
        tTable
        lblPose
        btnGrid
    end

    methods
        function app = ManipulatorApp()
            % [theta, d, a, alpha]  (R-P-R-R)
            app.DH_Base = [
                0, 0.25, 0.0,  -pi/2;
                0, 0.10, 0.0,   0.0;
                0, 0.00, 0.45,  0.0;
                0, 0.00, 0.40,  0.0
            ];
            app.Floor_Objs = [0.45 0.15 0; 0.50 -0.10 0; 0.35 -0.35 0];
            app.Shelf_Poss = [0.30 0.40 0.30; -0.30 0.40 0.50; 0.40 -0.30 0.70];
            app.Obj_Status = [0, 0, 0];   % 0 floor, -1 held, 1..3 shelf
            app.Held_ID = 0;
            app.Home_Tip = [0.28, 0, 0.50];
            app.Tip = app.Home_Tip;
            app.Q_Current = app.solveIK(app.Tip);
            app.IsAnimating = false;

            app.fig = uifigure('Name', 'PDE4431 Industrial Manipulator-Kinematics Modelling', ...
                'Position', [100 100 1150 700], 'Color', [0.27 0.31 0.35]);
            app.ax = uiaxes(app.fig, 'Position', [340 60 770 610]);
            app.lblStatus = uilabel(app.fig, 'Position', [340 20 770 30], 'Text', '', ...
                'FontWeight', 'bold', 'FontColor', [0.9 0.9 0.9]);
            app.panel = uipanel(app.fig, 'Title', 'Control Panel', 'Position', [20 20 300 650], ...
                'BackgroundColor', [0.22 0.26 0.30], 'ForegroundColor', [0.9 0.9 0.9]);

            % Grid layout keeps everything tidy when the window is resized
            app.btnGrid = uigridlayout(app.panel, [13 1], ...
                'RowHeight', {'1x','1x','1x','1x','1x','1x','1x','1.2x','1x',22,128,22,128}, ...
                'RowSpacing', 4, 'Padding', [10 8 10 8], ...
                'BackgroundColor', [0.22 0.26 0.30]);

            app.addButton(1, 'Home Position', @() app.moveToHome());
            for i = 1:3
                app.addButton(1 + i, sprintf('Pick Object %d', i), @() app.pickObject(i));
                app.addButton(4 + i, sprintf('Place on Shelf %d', i), @() app.placeOnShelf(i));
            end
            app.addButton(8, 'Animate Full Sequence', @() app.runFullAnimation());
            app.addButton(9, 'Reset Simulation', @() app.resetSim());

            lbl = uilabel(app.btnGrid, 'Text', 'D-H Parameters (live)', ...
                'FontWeight', 'bold', 'FontColor', [0.9 0.9 0.9]);
            lbl.Layout.Row = 10;
            app.dhTable = uitable(app.btnGrid, 'RowName', {}, ...
                'ColumnName', {'Joint', 'theta', 'd (m)', 'a (m)', 'alpha'}, ...
                'ColumnWidth', {'1x', '1x', '1x', '1x', '1x'});
            app.dhTable.Layout.Row = 11;

            app.lblPose = uilabel(app.btnGrid, 'Text', '', ...
                'FontWeight', 'bold', 'FontColor', [0.9 0.9 0.9]);
            app.lblPose.Layout.Row = 12;
            app.tTable = uitable(app.btnGrid, 'RowName', {}, ...
                'ColumnName', {'n', 'o', 'a', 'p'}, ...
                'ColumnWidth', {'1x', '1x', '1x', '1x'});
            app.tTable.Layout.Row = 13;

            app.updatePlot();
            app.lblStatus.Text = 'Status: Ready.';
        end

        function addButton(app, row, label, action)
            b = uibutton(app.btnGrid, 'Text', label, 'FontSize', 14, ...
                'ButtonPushedFcn', @(~,~) app.runAction(action));
            b.Layout.Row = row;
        end

        function runAction(app, action)
            % Ignore clicks while the robot is still moving
            if app.IsAnimating, return; end
            app.IsAnimating = true;
            done = onCleanup(@() app.finishAction());
            action();
        end

        function finishAction(app)
            app.IsAnimating = false;
        end

        function q = solveIK(~, p)
            % Analytical inverse kinematics, always elbow-up
            L1 = 0.45; L2 = 0.40;
            h = p(3) - 0.25;
            rho = hypot(p(1), p(2));
            D = 0.05 + 0.25*p(3) + 0.6*(rho - 0.28);  % slide (prismatic)
            r = sqrt(rho^2 - D^2);           % forward reach
            if hypot(r, h) > 0.97*(L1 + L2)
                r = sqrt((0.97*(L1 + L2))^2 - h^2);
                D = sqrt(rho^2 - r^2);
            end
            q1 = atan2(p(2), p(1)) - atan2(D, r);
            q4 = acos((r^2 + h^2 - L1^2 - L2^2) / (2*L1*L2));
            q3 = atan2(-h, r) - atan2(L2*sin(q4), L1 + L2*cos(q4));
            q = [q1, D - 0.10, q3, q4];
        end

        function moveLine(app, target)
            % Move in cylindrical coordinates (radius, angle, height)
            if norm(target - app.Tip) < 1e-6, return; end
            a = [hypot(app.Tip(1), app.Tip(2)), atan2(app.Tip(2), app.Tip(1)), app.Tip(3)];
            b = [hypot(target(1), target(2)), atan2(target(2), target(1)), target(3)];
            path = trajectoryPlanner(a, b, 0.8, 30);
            for k = 1:size(path, 1)
                app.Tip = [path(k,1)*cos(path(k,2)), path(k,1)*sin(path(k,2)), path(k,3)];
                app.Q_Current = app.solveIK(app.Tip);
                app.updatePlot();
                drawnow;
                pause(1/60);
            end
            app.Tip = target;
        end

        function p = pullBack(app, p)
            % Same direction and height, but inside all the shelves
            a = atan2(p(2), p(1));
            p = [app.Home_Tip(1)*cos(a), app.Home_Tip(1)*sin(a), p(3)];
        end

        function visit(app, spot, hoverZ, lowZ)
            % Pull back, turn, reach out, then lower straight down
            hover = [spot(1), spot(2), hoverZ];
            app.moveLine(app.pullBack(app.Tip));
            app.moveLine(app.pullBack(hover));
            app.moveLine(hover);
            app.moveLine([spot(1), spot(2), lowZ]);
        end

        function moveToHome(app)
            app.moveLine(app.pullBack(app.Tip));
            app.moveLine(app.Home_Tip);
            app.lblStatus.Text = 'Status: At home position';
        end

        function pickObject(app, i)
            if app.Held_ID ~= 0 || app.Obj_Status(i) ~= 0
                app.lblStatus.Text = 'Status: Gripper full or object already placed';
                return;
            end
            spot = app.Floor_Objs(i, :);
            app.lblStatus.Text = sprintf('Status: Picking Object %d', i);
            app.visit(spot, 0.30, 0.06);
            app.Held_ID = i;
            app.Obj_Status(i) = -1;
            app.updatePlot();
            pause(0.2);
            app.moveLine([spot(1), spot(2), 0.30]);
        end

        function placeOnShelf(app, s)
            if app.Held_ID == 0 || any(app.Obj_Status == s)
                app.lblStatus.Text = 'Status: Pick an object first, and use an empty shelf';
                return;
            end
            spot = app.Shelf_Poss(s, :);
            app.lblStatus.Text = sprintf('Status: Placing on Shelf %d', s);
            app.visit(spot, spot(3) + 0.12, spot(3) + 0.07);
            app.Obj_Status(app.Held_ID) = s;
            app.Held_ID = 0;
            app.updatePlot();
            pause(0.2);
            app.moveLine([spot(1), spot(2), spot(3) + 0.12]);
        end

        function runFullAnimation(app)
            app.resetSim();
            pause(0.5);
            for i = 1:3
                app.pickObject(i);
                app.placeOnShelf(i);
            end
            app.moveToHome();
            app.lblStatus.Text = 'Status: Full sequence completed!';
        end

        function resetSim(app)
            app.Obj_Status = [0, 0, 0];
            app.Held_ID = 0;
            app.Tip = app.Home_Tip;
            app.Q_Current = app.solveIK(app.Tip);
            app.updatePlot();
            app.lblStatus.Text = 'Status: Simulation reset.';
        end

        function updateDHTable(app)
            % Fixed D-H values plus the current joint variables
            dh = app.DH_Base;
            q = app.Q_Current;
            dh([1 3 4], 1) = dh([1 3 4], 1) + q([1 3 4])';
            dh(2, 2) = dh(2, 2) + q(2);
            names = {'1 (R)'; '2 (P)'; '3 (R)'; '4 (R)'};
            app.dhTable.Data = [names, compose('%.1f', rad2deg(dh(:,1))), ...
                compose('%.3f', dh(:,2)), compose('%.2f', dh(:,3)), ...
                compose('%.0f', rad2deg(dh(:,4)))];

            % End effector pose from forward kinematics
            T = forwardKinematics(q, app.DH_Base);
            app.tTable.Data = round(T, 3);
            app.lblPose.Text = sprintf('End effector: X %.2f  Y %.2f  Z %.2f m', T(1:3, 4));
        end

        function updatePlot(app)
            plotManipulator(app.ax, app.Q_Current, app.DH_Base, app.Obj_Status, ...
                app.Held_ID, app.Floor_Objs, app.Shelf_Poss);
            app.updateDHTable();
        end
    end
end
