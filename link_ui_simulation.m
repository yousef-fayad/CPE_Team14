function appOut = link_ui_simulation(app)
% LINK_UI_SIMULATION Links UI_Final with main_ballistic.cpp and rocket_landing_from_csv.m.
%
% Responsibilities:
%   - Provides 3 default rocket presets ('CRS 11', 'Falcon Heavy Booster', 'Light Booster') + 'Custom'
%   - Automatically switches dropdown to 'Custom' whenever any field is edited and does not
%     match one of the 3 default rocket options (and snaps back if edited back to match a preset)
%   - Validates UI inputs (k-gains and actuators remain in C++; vx/vy computed in C++)
%   - Exports landing_inputs.csv, runs CPE_Team14.exe, and plots results via rocket_landing_from_csv.m

    if nargin < 1 || isempty(app) || ~isvalid(app)
        app = UI_Final;
        if nargout > 0
            appOut = app;
        end
        return;
    end

    if nargout > 0
        appOut = app;
    end

    % Prevent duplicate initialization if already linked
    if isappdata(app.UIFigure, 'CPETeam14Linked')
        return;
    end
    setappdata(app.UIFigure, 'CPETeam14Linked', true);

    appDir = fileparts(mfilename('fullpath'));
    if isempty(appDir)
        appDir = pwd;
    end
    if ~contains(path, appDir)
        addpath(appDir);
    end
    setappdata(app.UIFigure, 'AppDir', appDir);

    % Expand figure slightly to add a clean bottom action bar without overlapping panels
    figPos = app.UIFigure.Position;
    if figPos(4) < 520
        shiftY = 48;
        app.UIFigure.Position = [figPos(1), max(40, figPos(2) - shiftY), figPos(3), figPos(4) + shiftY];
        children = app.UIFigure.Children;
        for idx = 1:numel(children)
            p = children(idx).Position;
            children(idx).Position = [p(1), p(2) + shiftY, p(3), p(4)];
        end
    end
    app.UIFigure.Name = 'Rocket Landing Simulator - CPE Team 14';

    % Ensure dropdown has the 3 default presets + Custom and enough width for names
    presets = getRocketPresets();
    presetNames = {presets.name};
    app.RealRocketDataDropDown.Items = [presetNames, {'Custom'}];
    ddPos = app.RealRocketDataDropDown.Position;
    app.RealRocketDataDropDown.Position = [ddPos(1), ddPos(2), max(ddPos(3), 160), ddPos(4)];

    % Update labels for clarity relative to main_ballistic.cpp
    app.AngleEditFieldLabel.Text = 'Entry Angle';
    app.AngleEditFieldLabel.Position = [132 48 65 22];
    app.AngleEditField.Tooltip = {'Entry flight-path angle below horizontal (deg). C++ computes vx and vy.'};

    app.VelocityEditField.Tooltip = {'Entry speed magnitude (m/s). C++ computes vx and vy.'};

    app.AltitudeEditField_2Label.Text = 'Start X Position (m)';
    app.AltitudeEditField_2.Tooltip = {'Initial horizontal X position (m). Landing pad is at X = 0.'};

    app.PositionErrorEditField.Tooltip = {'Maximum allowed landing distance from pad X = 0 (m).'};

    % Add Run Simulation & Show Graphs buttons in the bottom bar
    uibutton(app.UIFigure, 'push', ...
        'Position', [31 14 275 34], ...
        'Text', 'Run C++ Simulation', ...
        'FontSize', 12, ...
        'FontWeight', 'bold', ...
        'BackgroundColor', [0.12 0.55 0.25], ...
        'FontColor', [1 1 1], ...
        'ButtonPushedFcn', @(~, ~) onRunSimulation(app));

    uibutton(app.UIFigure, 'push', ...
        'Position', [335 14 280 34], ...
        'Text', 'Show Graphs & Animation', ...
        'FontSize', 12, ...
        'FontWeight', 'bold', ...
        'BackgroundColor', [0.15 0.45 0.85], ...
        'FontColor', [1 1 1], ...
        'ButtonPushedFcn', @(~, ~) onShowGraphs(app));

    % Wire buttons and dropdown
    app.DefaultValuesButton.ButtonPushedFcn = @(~, ~) applyPreset(app, 'CRS 11');
    app.SettingsButton.Text = 'C++ Fixed Info';
    app.SettingsButton.ButtonPushedFcn = @(~, ~) onShowFixedInfo(app);
    app.RealRocketDataDropDown.ValueChangedFcn = @(~, ~) onDropdownChanged(app);

    % Attach ValueChangedFcn to all numeric input fields for auto-switch to Custom
    fields = getAllEditFields(app);
    for idx = 1:numel(fields)
        fields{idx}.ValueChangedFcn = @(~, ~) syncDropdownWithFields(app);
    end

    % Initialize UI with CRS 11 defaults matching main_ballistic.cpp
    applyPreset(app, 'CRS 11');
end

%% ========================================================================
%  PRESET DEFINITIONS (3 Default Rockets + Custom)
%  ========================================================================
function presets = getRocketPresets()
    % Preset 1: CRS 11 (Exact defaults from main_ballistic.cpp)
    p1.name = 'CRS 11';
    p1.startTime = 0.0;
    p1.initialAltitude = 1200.0;
    p1.entrySpeed = 117.0;
    p1.entryAngleDeg = 65.0;
    p1.startX = -380.9;
    p1.dryMass = 22200.0;
    p1.initialPropellant = 4400.0;
    p1.referenceArea = 10.0;
    p1.dragCoefficient = 0.55;
    p1.specificImpulse = 282.0;
    p1.controllerResponseTime = 1.0;
    p1.maxThrust = 650000.0;
    p1.minThrust = 120000.0;
    p1.gravity = 9.80665;
    p1.seaLevelDensity = 1.225;
    p1.scaleHeight = 8500.0;
    p1.timestep = 0.02;
    p1.burnmargin = 35.0;
    p1.targetDecentDecel = 2.0;
    p1.maxSafeTouchdownSpeed = 5.474;
    p1.maxSafeHorizontalSpeed = 2.0;
    p1.maxLandingPositionError = 1.0;

    % Preset 2: Falcon Heavy Side Booster (Heavier booster, higher & faster entry)
    p2.name = 'Falcon Heavy Booster';
    p2.startTime = 0.0;
    p2.initialAltitude = 1500.0;
    p2.entrySpeed = 130.0;
    p2.entryAngleDeg = 70.0;
    p2.startX = -353.0;
    p2.dryMass = 25000.0;
    p2.initialPropellant = 5200.0;
    p2.referenceArea = 10.5;
    p2.dragCoefficient = 0.55;
    p2.specificImpulse = 282.0;
    p2.controllerResponseTime = 1.0;
    p2.maxThrust = 760000.0;
    p2.minThrust = 140000.0;
    p2.gravity = 9.80665;
    p2.seaLevelDensity = 1.225;
    p2.scaleHeight = 8500.0;
    p2.timestep = 0.02;
    p2.burnmargin = 40.0;
    p2.targetDecentDecel = 2.0;
    p2.maxSafeTouchdownSpeed = 5.474;
    p2.maxSafeHorizontalSpeed = 2.0;
    p2.maxLandingPositionError = 1.0;

    % Preset 3: Light Booster (Compact reusable stage, steeper lower-altitude entry)
    p3.name = 'Light Booster';
    p3.startTime = 0.0;
    p3.initialAltitude = 1000.0;
    p3.entrySpeed = 95.0;
    p3.entryAngleDeg = 72.0;
    p3.startX = -180.0;
    p3.dryMass = 15000.0;
    p3.initialPropellant = 3000.0;
    p3.referenceArea = 7.5;
    p3.dragCoefficient = 0.50;
    p3.specificImpulse = 290.0;
    p3.controllerResponseTime = 0.8;
    p3.maxThrust = 450000.0;
    p3.minThrust = 85000.0;
    p3.gravity = 9.80665;
    p3.seaLevelDensity = 1.225;
    p3.scaleHeight = 8500.0;
    p3.timestep = 0.02;
    p3.burnmargin = 30.0;
    p3.targetDecentDecel = 2.0;
    p3.maxSafeTouchdownSpeed = 5.0;
    p3.maxSafeHorizontalSpeed = 2.0;
    p3.maxLandingPositionError = 1.5;

    presets = [p1, p2, p3];
end

function fields = getAllEditFields(app)
    fields = { ...
        app.TimeEditField, ...
        app.AltitudeEditField, ...
        app.VelocityEditField, ...
        app.AngleEditField, ...
        app.AltitudeEditField_2, ...
        app.RocketDryMassEditField, ...
        app.InitialPropellantMassEditField, ...
        app.ReferenceAreaEditField, ...
        app.DragCoefficientEditField, ...
        app.SpecificImpulseEditField, ...
        app.ResponsetimeEditField, ...
        app.MaximumThrustEditField, ...
        app.MinimumThrustEditField, ...
        app.GravityEditField, ...
        app.AirDensitySeaLevelEditField, ...
        app.ScaleHeightEditField, ...
        app.TimeStepEditField, ...
        app.BurnMarginEditField, ...
        app.DecelerationEditField, ...
        app.TouchdownSpeedEditField, ...
        app.HorizontalSpeedEditField, ...
        app.PositionErrorEditField ...
    };
end

function s = readUIFields(app)
    s.startTime               = app.TimeEditField.Value;
    s.initialAltitude         = app.AltitudeEditField.Value;
    s.entrySpeed              = app.VelocityEditField.Value;
    s.entryAngleDeg           = app.AngleEditField.Value;
    s.startX                  = app.AltitudeEditField_2.Value;

    s.dryMass                 = app.RocketDryMassEditField.Value;
    s.initialPropellant       = app.InitialPropellantMassEditField.Value;
    s.referenceArea           = app.ReferenceAreaEditField.Value;
    s.dragCoefficient         = app.DragCoefficientEditField.Value;
    s.specificImpulse         = app.SpecificImpulseEditField.Value;
    s.controllerResponseTime  = app.ResponsetimeEditField.Value;
    s.maxThrust               = app.MaximumThrustEditField.Value;
    s.minThrust               = app.MinimumThrustEditField.Value;

    s.gravity                 = app.GravityEditField.Value;
    s.seaLevelDensity         = app.AirDensitySeaLevelEditField.Value;
    s.scaleHeight             = app.ScaleHeightEditField.Value;

    s.timestep                = app.TimeStepEditField.Value;
    s.burnmargin              = app.BurnMarginEditField.Value;

    s.targetDecentDecel       = app.DecelerationEditField.Value;
    s.maxSafeTouchdownSpeed   = app.TouchdownSpeedEditField.Value;
    s.maxSafeHorizontalSpeed  = app.HorizontalSpeedEditField.Value;
    s.maxLandingPositionError = app.PositionErrorEditField.Value;
end

function writeUIFields(app, s)
    app.TimeEditField.Value                  = s.startTime;
    app.AltitudeEditField.Value              = s.initialAltitude;
    app.VelocityEditField.Value              = s.entrySpeed;
    app.AngleEditField.Value                 = s.entryAngleDeg;
    app.AltitudeEditField_2.Value            = s.startX;

    app.RocketDryMassEditField.Value         = s.dryMass;
    app.InitialPropellantMassEditField.Value = s.initialPropellant;
    app.ReferenceAreaEditField.Value         = s.referenceArea;
    app.DragCoefficientEditField.Value       = s.dragCoefficient;
    app.SpecificImpulseEditField.Value       = s.specificImpulse;
    app.ResponsetimeEditField.Value          = s.controllerResponseTime;
    app.MaximumThrustEditField.Value         = s.maxThrust;
    app.MinimumThrustEditField.Value         = s.minThrust;

    app.GravityEditField.Value               = s.gravity;
    app.AirDensitySeaLevelEditField.Value    = s.seaLevelDensity;
    app.ScaleHeightEditField.Value           = s.scaleHeight;

    app.TimeStepEditField.Value              = s.timestep;
    app.BurnMarginEditField.Value            = s.burnmargin;

    app.DecelerationEditField.Value          = s.targetDecentDecel;
    app.TouchdownSpeedEditField.Value        = s.maxSafeTouchdownSpeed;
    app.HorizontalSpeedEditField.Value       = s.maxSafeHorizontalSpeed;
    app.PositionErrorEditField.Value         = s.maxLandingPositionError;
end

%% ========================================================================
%  PRESET SELECTION & AUTO-SWITCH TO CUSTOM
%  ========================================================================
function applyPreset(app, presetName)
    presets = getRocketPresets();
    for idx = 1:numel(presets)
        if strcmp(presets(idx).name, presetName)
            writeUIFields(app, presets(idx));
            app.RealRocketDataDropDown.Value = presets(idx).name;
            return;
        end
    end
end

function onDropdownChanged(app)
    selected = app.RealRocketDataDropDown.Value;
    if strcmp(selected, 'Custom')
        % Keep current field values so the user can edit them freely
        return;
    end
    applyPreset(app, selected);
end

function syncDropdownWithFields(app)
    current = readUIFields(app);
    presets = getRocketPresets();
    paramNames = fieldnames(current);
    tol = 1e-6;

    matchedPreset = 'Custom';
    for pIdx = 1:numel(presets)
        isMatch = true;
        for fIdx = 1:numel(paramNames)
            fn = paramNames{fIdx};
            if abs(current.(fn) - presets(pIdx).(fn)) > tol * max(1.0, abs(presets(pIdx).(fn)))
                isMatch = false;
                break;
            end
        end
        if isMatch
            matchedPreset = presets(pIdx).name;
            break;
        end
    end

    if ~strcmp(app.RealRocketDataDropDown.Value, matchedPreset)
        app.RealRocketDataDropDown.Value = matchedPreset;
    end
end

%% ========================================================================
%  VALIDATION, CSV EXPORT, C++ EXECUTION & PLOTTING
%  ========================================================================
function [isValid, errMsg] = validateInputs(s)
    isValid = true;
    errMsg = '';

    if s.initialAltitude <= 0
        isValid = false; errMsg = 'Initial Altitude must be greater than 0.'; return;
    end
    if s.entrySpeed < 0
        isValid = false; errMsg = 'Entry Velocity cannot be negative.'; return;
    end
    if s.dryMass <= 0
        isValid = false; errMsg = 'Rocket Dry Mass must be greater than 0.'; return;
    end
    if s.initialPropellant < 0
        isValid = false; errMsg = 'Initial Propellant Mass cannot be negative.'; return;
    end
    if s.referenceArea <= 0 || s.dragCoefficient < 0
        isValid = false; errMsg = 'Reference Area must be positive and Drag Coefficient non-negative.'; return;
    end
    if s.specificImpulse <= 0
        isValid = false; errMsg = 'Specific Impulse must be positive.'; return;
    end
    if s.minThrust < 0 || s.maxThrust <= s.minThrust
        isValid = false; errMsg = 'Maximum Thrust must be greater than Minimum Thrust (>= 0).'; return;
    end
    if s.gravity <= 0 || s.seaLevelDensity < 0 || s.scaleHeight <= 0
        isValid = false; errMsg = 'Gravity and Scale Height must be positive; Air Density non-negative.'; return;
    end
    if s.timestep <= 0 || s.timestep > 1.0
        isValid = false; errMsg = 'Time Step must be in (0, 1.0] seconds.'; return;
    end
    if s.targetDecentDecel <= 0 || s.maxSafeTouchdownSpeed <= 0 || ...
       s.maxSafeHorizontalSpeed <= 0 || s.maxLandingPositionError <= 0
        isValid = false; errMsg = 'All Targets at Landing values must be positive.'; return;
    end
end

function writeInputsCSV(s, csvPath)
    fid = fopen(csvPath, 'w');
    if fid == -1
        error('Cannot open %s for writing.', csvPath);
    end
    cleanup = onCleanup(@() fclose(fid));

    fprintf(fid, 'parameter,value\n');
    fields = fieldnames(s);
    for idx = 1:numel(fields)
        fn = fields{idx};
        fprintf(fid, '%s,%.8f\n', fn, s.(fn));
    end
end

function exePath = findCppExecutable(appDir)
    candidates = {
        fullfile(appDir, 'x64', 'Debug', 'CPE_Team14.exe'), ...
        fullfile(appDir, 'x64', 'Release', 'CPE_Team14.exe'), ...
        fullfile(appDir, 'CPE_Team14', 'x64', 'Debug', 'CPE_Team14.exe'), ...
        fullfile(appDir, 'CPE_Team14', 'x64', 'Release', 'CPE_Team14.exe'), ...
        fullfile(appDir, 'CPE_Team14.exe')
    };

    exePath = '';
    for idx = 1:numel(candidates)
        if isfile(candidates{idx})
            exePath = candidates{idx};
            return;
        end
    end
end

function onRunSimulation(app)
    s = readUIFields(app);
    [isValid, errMsg] = validateInputs(s);
    if ~isValid
        uialert(app.UIFigure, errMsg, 'Invalid Input');
        return;
    end

    appDir = getappdata(app.UIFigure, 'AppDir');
    inputsCsv = fullfile(appDir, 'landing_inputs.csv');
    writeInputsCSV(s, inputsCsv);

    exePath = findCppExecutable(appDir);
    if isempty(exePath)
        uialert(app.UIFigure, ...
            'CPE_Team14.exe was not found. Build CPE_Team14.vcxproj in Visual Studio first.', ...
            'Missing C++ Executable');
        return;
    end

    cmd = sprintf('"%s" "%s"', exePath, inputsCsv);
    [status, cmdOut] = system(cmd);
    if status ~= 0
        uialert(app.UIFigure, ...
            sprintf('C++ simulation failed (exit code %d):\n\n%s', status, cmdOut), ...
            'Simulation Error');
        return;
    end

    msg = sprintf('C++ simulation finished!\n\n%s\nClick "Show Graphs" to display plots and animation.', strtrim(cmdOut));
    choice = uiconfirm(app.UIFigure, msg, 'Simulation Complete', ...
        'Options', {'Show Graphs', 'Close'}, ...
        'DefaultOption', 1, ...
        'CancelOption', 2, ...
        'Icon', 'info');

    if strcmp(choice, 'Show Graphs')
        onShowGraphs(app);
    end
end

function onShowGraphs(app)
    appDir = getappdata(app.UIFigure, 'AppDir');
    landingCsv = fullfile(appDir, 'landing_data.csv');
    if ~isfile(landingCsv)
        uialert(app.UIFigure, ...
            'landing_data.csv not found. Run the C++ simulation first.', ...
            'CSV Not Found', 'Icon', 'warning');
        return;
    end

    s = readUIFields(app);
    rocket_landing_from_csv(landingCsv, s);
end

function onShowFixedInfo(app)
    s = readUIFields(app);
    vx = s.entrySpeed * cosd(s.entryAngleDeg);
    vy = -s.entrySpeed * sind(s.entryAngleDeg);

    msg = sprintf([ ...
        'Computed Initial Velocity (in C++):\n' ...
        '  vx = %.3f m/s,  vy = %.3f m/s\n\n' ...
        'Fixed C++ Controller Gains (not UI inputs):\n' ...
        '  kpX = 0.1,  kdX = 1.2\n' ...
        '  kpY = 0.0,  kdY = 2.5\n' ...
        '  maxAngularRate = 5.0 deg/s\n\n' ...
        'Fixed C++ Actuators (not UI inputs):\n' ...
        '  Grid Fins: ON (6.0 m^2, max 25 deg)\n' ...
        '  Cold Gas:  ON (5000 N max, 60 kg, Isp 70 s)\n' ...
        '  Landing Pad: X = 0 m, Target Alt = 0 m'], ...
        vx, vy);

    uialert(app.UIFigure, msg, 'C++ Fixed Parameters & Computed Velocity', 'Icon', 'info');
end
