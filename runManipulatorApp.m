function runManipulatorApp()
    % RUNMANIPULATORAPP Launches the interactive MATLAB UI for PDE4431 Coursework 2.
    % Uses the ManipulatorApp class for robust callback and variable management.

    % Launch the app
    app = ManipulatorApp();

    % The app object will stay in memory as long as the uifigure is open
    % because the figure's callbacks hold a reference to it.
    % Buttons are automatically disabled during animations and re-enabled after.

    % Return the app object so the user can interact with it
    disp('PDE4431 Kinematics Simulation launched successfully.');
    disp('Use the UI controls to move the manipulator, pick & place objects,');
    disp('and run the full animation sequence.');
end
