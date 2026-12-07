function results = rocket_landing_from_csv(csvFile, settings)
% ROCKET LANDING PLOTS FROM C++ CSV
% Run:  rocket_landing_from_csv                 (reads landing_data.csv)
%       rocket_landing_from_csv('other.csv')    (reads another file)
%       rocket_landing_from_csv(csvFile, settings) (uses UI/custom settings)
% No simulation is done here. All data comes from the CSV written by main_ballistic.cpp.
% Expected columns (as written by main_ballistic.cpp):
%   time_s, altitude_m, x_m, vx_mps, vy_mps, mass_kg, angle_rad,
%   thrust_N, throttle, drag_x_N, drag_y_N, braking_distance_m
close all;
if nargin < 1 || isempty(csvFile)
    csvFile = 'landing_data.csv';
end

%% SETTINGS (loaded from UI struct or landing_inputs.csv, with CRS-11 defaults)
g = 9.80665;
dryMass = 22200.0;             % kg
specificImpulse = 282.0;       % s
maxSafeHorizontalSpeed = 2.0;  % m/s
maxSafeVerticalSpeed = 5.474;  % m/s
landingAreaX = 0.0;            % m
landingAreaTolerance = 1.0;    % m  (matches main_ballistic.cpp maxLandingPositionError)
appendTouchdownRow = true;     % main_ballistic.cpp writes each row BEFORE its step, so the
                               % last row is one step above the ground. This adds
                               % the touchdown point by extrapolating that step.

% Read matching landing_inputs.csv next to csvFile if available
inputsFile = fullfile(fileparts(csvFile), 'landing_inputs.csv');
if isfile(inputsFile)
    try
        inpTbl = readtable(inputsFile, 'TextType', 'string');
        if all(ismember({'parameter','value'}, inpTbl.Properties.VariableNames))
            for idx = 1:height(inpTbl)
                pName = strtrim(char(inpTbl.parameter(idx)));
                pVal  = inpTbl.value(idx);
                if isnan(pVal), continue; end
                switch pName
                    case 'gravity',                 g = pVal;
                    case 'dryMass',                 dryMass = pVal;
                    case 'specificImpulse',         specificImpulse = pVal;
                    case 'maxSafeHorizontalSpeed',  maxSafeHorizontalSpeed = pVal;
                    case 'maxSafeTouchdownSpeed',   maxSafeVerticalSpeed = pVal;
                    case 'maxLandingPositionError', landingAreaTolerance = pVal;
                end
            end
        end
    catch
        % Fall back to defaults / explicit settings if CSV cannot be parsed
    end
end

if nargin >= 2 && isstruct(settings)
    if isfield(settings, 'gravity'),                 g = settings.gravity; end
    if isfield(settings, 'dryMass'),                 dryMass = settings.dryMass; end
    if isfield(settings, 'specificImpulse'),         specificImpulse = settings.specificImpulse; end
    if isfield(settings, 'maxSafeHorizontalSpeed'),  maxSafeHorizontalSpeed = settings.maxSafeHorizontalSpeed; end
    if isfield(settings, 'maxSafeTouchdownSpeed'),   maxSafeVerticalSpeed = settings.maxSafeTouchdownSpeed; end
    if isfield(settings, 'maxLandingPositionError'), landingAreaTolerance = settings.maxLandingPositionError; end
end

%% READ CSV
if ~isfile(csvFile)
    error('File not found: %s. Run the C++ program first, in the same folder.', csvFile);
end
T = readtable(csvFile);
required = {'time_s','altitude_m','x_m','vx_mps','vy_mps','mass_kg', ...
            'angle_rad','thrust_N','throttle'};
missing = required(~ismember(required, T.Properties.VariableNames));
if ~isempty(missing)
    error('CSV is missing columns: %s', strjoin(missing, ', '));
end

timeHistory     = T.time_s(:);
xHistory        = T.x_m(:);
yHistory        = T.altitude_m(:);
vxHistory       = T.vx_mps(:);
vyHistory       = T.vy_mps(:);
massHistory     = T.mass_kg(:);
angleHistory    = rad2deg(T.angle_rad(:));
thrustHistory   = T.thrust_N(:);
throttleHistory = T.throttle(:);
flowHistory     = thrustHistory / (specificImpulse * g);

% Optional columns written by main_actuators.cpp (grid fins / cold gas)
hasActuators = all(ismember({'fin_force_N','coldgas_force_N','coldgas_remaining_kg'}, ...
    T.Properties.VariableNames));
if hasActuators
    finHistory     = T.fin_force_N(:);
    gasHistory     = T.coldgas_force_N(:);
    gasLeftHistory = T.coldgas_remaining_kg(:);
end

%% OPTIONAL: UNCONTROLLED (BALLISTIC) TRAJECTORY
% main.cpp writes ballistic_data.csv next to landing_data.csv: the same rocket with
% no engine, fins or cold gas, only gravity and body drag.
ballisticFile = fullfile(fileparts(csvFile), 'ballistic_data.csv');
hasBallistic = isfile(ballisticFile);
if hasBallistic
    B = readtable(ballisticFile);
    ballTime = B.time_s(:);
    ballX    = B.x_m(:);
    ballY    = B.altitude_m(:);
end

%% OPTIONAL: ADD TOUCHDOWN POINT
if appendTouchdownRow && yHistory(end) > 0 && vyHistory(end) < 0 && numel(timeHistory) > 1
    stepDt = median(diff(timeHistory));
    dtEnd  = min(yHistory(end) / (-vyHistory(end)), stepDt);
    timeHistory(end+1,1)     = timeHistory(end) + dtEnd;
    xHistory(end+1,1)        = xHistory(end) + vxHistory(end) * dtEnd;
    yHistory(end+1,1)        = 0.0;
    vxHistory(end+1,1)       = vxHistory(end);
    vyHistory(end+1,1)       = vyHistory(end);
    massHistory(end+1,1)     = max(dryMass, massHistory(end) - flowHistory(end) * dtEnd);
    angleHistory(end+1,1)    = angleHistory(end);
    thrustHistory(end+1,1)   = thrustHistory(end);
    throttleHistory(end+1,1) = throttleHistory(end);
    flowHistory(end+1,1)     = flowHistory(end);
    if hasActuators
        finHistory(end+1,1)     = finHistory(end);
        gasHistory(end+1,1)     = gasHistory(end);
        gasLeftHistory(end+1,1) = gasLeftHistory(end);
    end
end

%% FINAL STATE AND RESULTS
t  = timeHistory(end);
x  = xHistory(end);
y  = yHistory(end);
vx = vxHistory(end);
vy = vyHistory(end);
mass = massHistory(end);

landingError = x - landingAreaX;
horizontalTouchdownSpeed = abs(vx);
verticalTouchdownSpeed = abs(vy);
successfulLanding = (y <= 0.1) && ...
    horizontalTouchdownSpeed <= maxSafeHorizontalSpeed && ...
    verticalTouchdownSpeed <= maxSafeVerticalSpeed && ...
    abs(landingError) <= landingAreaTolerance;

if successfulLanding
    fprintf('SUCCESS: safe landing inside the landing area.\n');
else
    fprintf('FAILURE: landing criteria were not all satisfied.\n');
end
fprintf('Touchdown time: %.4f s\n', t);
fprintf('Landing x-position: %.4f m\n', x);
fprintf('Horizontal touchdown speed: %.4f m/s\n', horizontalTouchdownSpeed);
fprintf('Vertical touchdown speed: %.4f m/s\n', verticalTouchdownSpeed);
fprintf('Horizontal landing error: %.4f m\n', landingError);
fprintf('Remaining propellant: %.4f kg\n', max(mass - dryMass, 0));
if hasBallistic
    fprintf('Uncontrolled rocket would land at x = %.4f m (%.4f m from the pad) at t = %.4f s\n', ...
        ballX(end), ballX(end) - landingAreaX, ballTime(end));
end

%% DERIVED FLIGHT DATA
initialX = xHistory(1);
initialY = yHistory(1);
velocityHistory = hypot(vxHistory, vyHistory);
horizontalDisplacement = xHistory - initialX;
verticalDisplacement = yHistory - initialY;
flightPathAngle = atan2d(vyHistory, vxHistory);
propellantRemaining = max(massHistory - dryMass, 0);

%% FIGURE 1: TRAJECTORY
figure('Name', 'Rocket Trajectory', 'Color', 'w');
plot(xHistory, yHistory, 'b-', 'LineWidth', 1.8);
hold on;
plot(landingAreaX, 0, 'kp', 'MarkerSize', 13, 'MarkerFaceColor', 'g');
plot([landingAreaX-landingAreaTolerance, landingAreaX+landingAreaTolerance], ...
    [0 0], 'g-', 'LineWidth', 7);
plot(xHistory(1), yHistory(1), 'go', 'MarkerFaceColor', 'g');
plot(xHistory(end), yHistory(end), 'ro', 'MarkerFaceColor', 'r');
legendLabels = {'Trajectory', 'Landing pad centre', 'Landing tolerance', ...
    'Initial position', 'Touchdown'};
if hasBallistic
    plot(ballX, ballY, 'k--', 'LineWidth', 1.5);
    plot(ballX(end), ballY(end), 'kx', 'MarkerSize', 11, 'LineWidth', 2);
    legendLabels = [legendLabels, {'Uncontrolled path', 'Uncontrolled impact'}];
end
grid on;
xlabel('Horizontal position (m)');
ylabel('Altitude (m)');
title('Rocket Descent Trajectory');
legend(legendLabels, 'Location', 'best');
ylim([0, max(yHistory)*1.08 + eps]);

%% FIGURE 2: FLIGHT GRAPHS (thrust angle added only if it changes)
hasAngle = (max(angleHistory) - min(angleHistory)) > 1e-6;
nRows = 5 + hasAngle;
figure('Name', 'Rocket Flight Data vs Time', 'Color', 'w');
subplot(nRows,1,1);
plot(timeHistory, propellantRemaining, 'LineWidth', 1.5);
grid on;
ylabel('Propellant (kg)');
title('Propellant Remaining vs Time');
subplot(nRows,1,2);
plot(timeHistory, 100*throttleHistory, 'LineWidth', 1.5);
grid on;
ylabel('Throttle (%)');
title('Throttle vs Time');
ylim([0 105]);
subplot(nRows,1,3);
plot(timeHistory, velocityHistory, 'LineWidth', 1.5);
grid on;
ylabel('Speed (m/s)');
title('Velocity Magnitude vs Time');
subplot(nRows,1,4);
plot(timeHistory, horizontalDisplacement, 'LineWidth', 1.5);
hold on;
plot(timeHistory, verticalDisplacement, 'LineWidth', 1.5);
grid on;
ylabel('Displacement (m)');
title('Displacement vs Time');
legend('Horizontal', 'Vertical', 'Location', 'best');
subplot(nRows,1,5);
plot(timeHistory, flightPathAngle, 'LineWidth', 1.5);
grid on;
ylabel('Angle (deg)');
title('Flight-Path Angle vs Time');
if hasAngle
    subplot(nRows,1,6);
    plot(timeHistory, angleHistory, 'LineWidth', 1.5);
    grid on;
    ylabel('Tilt (deg)');
    title('Thrust Tilt from Vertical vs Time');
end
xlabel('Time (s)');

%% FIGURE 3: ACTUATORS (only if the CSV has the columns)
if hasActuators
    figure('Name', 'Grid Fins and Cold Gas', 'Color', 'w');
    subplot(3,1,1);
    plot(timeHistory, finHistory/1000, 'LineWidth', 1.5);
    grid on;
    ylabel('Force (kN)');
    title('Grid-Fin Lateral Force vs Time');
    subplot(3,1,2);
    plot(timeHistory, gasHistory/1000, 'LineWidth', 1.5);
    grid on;
    ylabel('Force (kN)');
    title('Cold-Gas Lateral Force vs Time');
    subplot(3,1,3);
    plot(timeHistory, gasLeftHistory, 'LineWidth', 1.5);
    grid on;
    ylabel('Gas left (kg)');
    xlabel('Time (s)');
    title('Cold Gas Remaining vs Time');
end

%% FIGURE 4: ANIMATION
figure('Name', 'Animated Rocket Landing', 'Color', 'w');
plot(xHistory, yHistory, 'b--', 'LineWidth', 1.2);
hold on;
plot([landingAreaX-landingAreaTolerance, landingAreaX+landingAreaTolerance], ...
    [0 0], 'g-', 'LineWidth', 7);
plot(landingAreaX, 0, 'kp', 'MarkerSize', 13, 'MarkerFaceColor', 'g');
rocketMarker = plot(xHistory(1), yHistory(1), 'r^', ...
    'MarkerSize', 11, 'MarkerFaceColor', 'r');
pathMarker = plot(xHistory(1), yHistory(1), 'r-', 'LineWidth', 1.4);
animLabels = {'Full trajectory', 'Landing tolerance', 'Landing pad', ...
    'Rocket', 'Path travelled'};
if hasBallistic
    plot(ballX, ballY, 'k--', 'LineWidth', 1.2);
    ballMarker = plot(ballX(1), ballY(1), 'kv', ...
        'MarkerSize', 9, 'MarkerFaceColor', [0.5 0.5 0.5]);
    animLabels = [animLabels, {'Uncontrolled path', 'Uncontrolled rocket'}];
end
grid on;
xlabel('Horizontal position (m)');
ylabel('Altitude (m)');
title('Rocket Landing Animation');
legend(animLabels, 'Location', 'best');
ylim([0, max(yHistory)*1.08 + eps]);
frameCount = numel(timeHistory);
skip = max(1, ceil(frameCount / 400));
for k = 1:skip:frameCount
    set(rocketMarker, 'XData', xHistory(k), 'YData', yHistory(k));
    set(pathMarker, 'XData', xHistory(1:k), 'YData', yHistory(1:k));
    if hasBallistic
        % The uncontrolled rocket stays at its impact point once it has landed.
        set(ballMarker, ...
            'XData', interp1(ballTime, ballX, timeHistory(k), 'linear', ballX(end)), ...
            'YData', interp1(ballTime, ballY, timeHistory(k), 'linear', ballY(end)));
    end
    title(sprintf('Rocket Landing Animation - Time: %.2f s', timeHistory(k)));
    drawnow;
end
set(rocketMarker, 'XData', xHistory(end), 'YData', yHistory(end));
set(pathMarker, 'XData', xHistory, 'YData', yHistory);
title(sprintf('Simulation End - Time: %.2f s', timeHistory(end)));
drawnow;

if nargout > 0
    results = struct( ...
        'successfulLanding', successfulLanding, ...
        'touchdownTime', t, ...
        'touchdownX', x, ...
        'horizontalTouchdownSpeed', horizontalTouchdownSpeed, ...
        'verticalTouchdownSpeed', verticalTouchdownSpeed, ...
        'landingError', landingError, ...
        'remainingPropellant', max(mass - dryMass, 0));
end
end
