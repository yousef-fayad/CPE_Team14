#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
using namespace std;

// Falcon 9-inspired educational model: vertical landing only.
// All values are simplified from Falcon9, CRS-11 data.

const double pi = 3.141592653589793;

struct RocketState {
    double time;      // s
    double altitude;  // m; positive upward
    double velocityY;  // m/s; positive upward
    double velocityX;  // m/s; positive right
    double mass;      // kg
    double angle;     // degrees; angle with horizontal 
    double x;         // meters; -ve means before landing platform
};

struct Inputs {
    double gravity;
    double seaLevelDensity;
    double scaleHeight;

    double dryMass;
    double initialPropellant;
    double referenceArea;
    double dragCoefficient;
    double specificImpulse;

    double controllerResponseTime;
    double targetDecentDecel;
    double maxThrust;
    double minThrust;

    double timestep;
    double burnmargin;

    double maxSafeTouchdownSpeed;
    double maxSafeHorizontalSpeed;
    double maxLandingPositionError;

    const int landingPlatformPosition = 0;
    const int Target_altitude = 0;

    double kpX;
    double kdX;
    double kpY;
    double kdY;
    double maxAngularRate;  // rad/s

    // ---- Optional actuators (switches) ----
    bool   useGridFins;
    double finArea;           // m^2   total fin planform area
    double finLiftSlope;      // per rad of deflection (lift coefficient slope)
    double finMaxDeflection;  // rad
    double finExtraCdA;       // m^2   extra drag (Cd*Area) while fins are deployed

    bool   useColdGas;
    double coldGasMaxForce;   // N     lateral force, perpendicular to the rocket axis
    double coldGasIsp;        // s
    double coldGasMass;       // kg    gas available
    double coldGasDeadband;   // N     do not fire for smaller requests
};

struct Actuators {
    double finForce = 0.0;   // N, along the rocket's lateral axis
    double finX = 0.0;
    double finY = 0.0;
    double gasForce = 0.0;   // N, along the rocket's lateral axis
    double gasX = 0.0;
    double gasY = 0.0;
};

double degreesToRadians(double angleDegrees);

void calculateController(
    RocketState& rocket,
    const Inputs& input,
    double drag_x,
    double drag_y,
    double dynamicPressure,
    bool landingBurnStarted,
    double& coldGasRemaining,
    double& thrust,
    double& thrust_x,
    double& thrust_y,
    Actuators& act
);

bool checkLandingSuccess(
    const RocketState& rocket,
    const Inputs& input
);

bool loadInputsFromCSV(
    const string& filename,
    Inputs& input,
    double& startTime,
    double& entrySpeed,
    double& entryAngleDeg,
    double& startX,
    double& initialAltitude
);


int main(int argc, char* argv[]) {
    Inputs input{
        9.80665,   // gravity
        1.225,     // seaLevelDensity
        8500.0,    // scaleHeight

        22200.0,   // dryMass
        4400.0,    // initialPropellant
        10.0,      // referenceArea
        0.55,      // dragCoefficient
        282.0,     // specificImpulse

        1.0,       // controllerResponseTime
        2.0,       // targetDecentDecel
        650000.0,  // maxThrust
        120000.0,  // minThrust

        0.02,      // timestep
        35.0,      // burnmargin

        5.474,     // maxSafeTouchdownSpeed
        2.0,       // maxSafeHorizontalSpeed
        1.0        // maxLandingPositionError
    };

    input.kpY = 0.0;
    input.kdY = 2.5;
    input.maxAngularRate = degreesToRadians(5.0);

    // =========================  SWITCHES  =========================
    input.useGridFins = true;    // aerodynamic lateral force (works any time, needs airspeed)
    input.useColdGas  = true;    // lateral gas thrusters (work any time, limited gas)
    // =============================================================

    // Grid fins: lateral force = q * area * liftSlope * deflection (saturates at max deflection)
    input.finArea          = 6.0;                    // m^2
    input.finLiftSlope     = 1.5;                    // per rad
    input.finMaxDeflection = degreesToRadians(25.0);
    input.finExtraCdA      = 1.0;                    // m^2 of extra drag while deployed

    // Cold gas thrusters: fire only for the force the fins and engine tilt cannot supply
    input.coldGasMaxForce = 5000.0;   // N
    input.coldGasIsp      = 70.0;     // s
    input.coldGasMass     = 60.0;     // kg
    input.coldGasDeadband = 200.0;    // N

    // Entry conditions: speed and angle below horizontal
    double startTime       = 0.0;     // s
    double initialAltitude = 1200.0;  // m
    double entrySpeed      = 117.0;   // m/s
    double entryAngleDeg   = 65.0;    // deg below horizontal
    double startX          = -380.9;  // m (pad is at 0)

    // Horizontal controller gains retuned for the actuator-assisted descent
    input.kpX = 0.1;
    input.kdX = 1.2;

    // Optional CSV input file from MATLAB UI (k-gains and actuators remain fixed in C++)
    const string inputFile = (argc > 1) ? argv[1] : "landing_inputs.csv";
    if (loadInputsFromCSV(inputFile, input, startTime, entrySpeed, entryAngleDeg, startX, initialAltitude)) {
        cout << "Loaded UI inputs from: " << inputFile << "\n";
    }

    /* Alternative preset: flatter entry with oversized fins and more gas
       entryAngleDeg = 55, startX = -515.1, kpX = 0.25, kdX = 1.2,
       finArea = 20, finLiftSlope = 2.0, finMaxDeflection = 30 deg,
       coldGasMaxForce = 20000, coldGasMass = 150                        */

    // Calculate vx and vy from entry speed and entry angle inside C++
    const double initialVelocityY = -entrySpeed * sin(degreesToRadians(entryAngleDeg));
    const double initialVelocityX =  entrySpeed * cos(degreesToRadians(entryAngleDeg));

    cout << fixed << setprecision(4);
    cout << "Initial vx = " << initialVelocityX << " m/s, vy = " << initialVelocityY << " m/s\n";

    RocketState rocket{
        startTime,                                  // time
        initialAltitude,                            // altitude
        initialVelocityY,                           // velocityY: descending
        initialVelocityX,                           // velocityX
        input.dryMass + input.initialPropellant,    // mass
        degreesToRadians(90.0),                     // thrust angle from horizontal: 90 = straight up
        startX                                      // x position
    };

    const filesystem::path inputPath(inputFile);
    const filesystem::path outputDir = inputPath.has_parent_path() ? inputPath.parent_path() : filesystem::path(".");
    const string landingCsvPath   = (outputDir / "landing_data.csv").string();
    const string ballisticCsvPath = (outputDir / "ballistic_data.csv").string();

    
    //Time, rockestate, propellant, throttle, vx, vy, 
    ofstream csv(landingCsvPath);
    csv << "time_s,altitude_m,x_m,vx_mps,vy_mps,mass_kg,"
        "angle_rad,thrust_N,throttle,drag_x_N,drag_y_N,"
        "braking_distance_m,fin_force_N,coldgas_force_N,coldgas_remaining_kg\n";
    csv << fixed << setprecision(4);

    bool landingBurnStarted = false;
    double coldGasRemaining = input.useColdGas ? input.coldGasMass : 0.0;

    // Uncontrolled reference rocket: same start, no engine, no fins, no cold gas.
    // Only gravity and the body's drag act on it (constant mass).
    RocketState ballistic = rocket;
    bool ballisticLanded = false;
    double ballisticLandingTime = 0.0;
    double ballisticLandingSpeed = 0.0;

    ofstream ballisticCsv(ballisticCsvPath);
    ballisticCsv << "time_s,x_m,altitude_m,vx_mps,vy_mps\n";
    ballisticCsv << fixed << setprecision(4);
    ballisticCsv << ballistic.time << ',' << ballistic.x << ',' << ballistic.altitude << ','
                 << ballistic.velocityX << ',' << ballistic.velocityY << '\n';

    while (rocket.altitude > 0.0 && (rocket.time - startTime) < 3600.0) {
        const double density =
            input.seaLevelDensity *
            exp(-rocket.altitude / input.scaleHeight);

        const double speed =
            hypot(rocket.velocityX, rocket.velocityY);

        const double dynamicPressure = 0.5 * density * speed * speed;

        // Drag area: body plus the extra drag of deployed grid fins.
        const double dragArea =
            input.dragCoefficient * input.referenceArea +
            (input.useGridFins ? input.finExtraCdA : 0.0);

        const double drag_x =
            -0.5 * density * dragArea * speed * rocket.velocityX;

        const double drag_y =
            -0.5 * density * dragArea * speed * rocket.velocityY;

        const double maxUpwardAcceleration =
            (input.maxThrust + drag_y) / rocket.mass - input.gravity;

        const double brakingDistance =
            (rocket.velocityY < 0.0 && maxUpwardAcceleration > 0.0)
            ? (rocket.velocityY * rocket.velocityY) /
            (2.0 * maxUpwardAcceleration)
            : 0.0;

        if (!landingBurnStarted &&
            rocket.altitude <= brakingDistance + input.burnmargin && rocket.mass > input.dryMass) {
            landingBurnStarted = true;

            cout << "Landing burn started at t = "
                << rocket.time << " s, altitude = "
                << rocket.altitude << " m\n";
        }

        double thrust = 0.0;
        double thrust_x = 0.0;
        double thrust_y = 0.0;

        Actuators act;

        calculateController(
            rocket, input, drag_x, drag_y, dynamicPressure,
            landingBurnStarted, coldGasRemaining,
            thrust, thrust_x, thrust_y, act
        );

        const double acceleration_x =
            (thrust_x + drag_x + act.finX + act.gasX) / rocket.mass;

        const double acceleration_y =
            (thrust_y + drag_y + act.finY + act.gasY) / rocket.mass - input.gravity;

        const double throttle = thrust / input.maxThrust;

        const double propellantFlowRate =
            thrust / (input.specificImpulse * input.gravity);

        csv << rocket.time << ','
            << rocket.altitude << ','
            << rocket.x << ','
            << rocket.velocityX << ','
            << rocket.velocityY << ','
            << rocket.mass << ','
            << rocket.angle << ','
            << thrust << ','
            << throttle << ','
            << drag_x << ','
            << drag_y << ','
            << brakingDistance << ','
            << act.finForce << ','
            << act.gasForce << ','
            << coldGasRemaining << '\n';

        // Semi-implicit Euler update: velocity first, then position.
        rocket.velocityX += acceleration_x * input.timestep;
        rocket.velocityY += acceleration_y * input.timestep;

        rocket.x += rocket.velocityX * input.timestep;
        rocket.altitude += rocket.velocityY * input.timestep;

        rocket.altitude = max(0.0, rocket.altitude);

        rocket.mass = max(
            input.dryMass,
            rocket.mass - propellantFlowRate * input.timestep
        );

        rocket.time += input.timestep;

        // Advance the uncontrolled rocket with the same integrator.
        if (!ballisticLanded) {
            const double bDensity =
                input.seaLevelDensity * exp(-ballistic.altitude / input.scaleHeight);
            const double bSpeed = hypot(ballistic.velocityX, ballistic.velocityY);
            const double bDragArea = input.dragCoefficient * input.referenceArea;

            const double bAccX =
                (-0.5 * bDensity * bDragArea * bSpeed * ballistic.velocityX) / ballistic.mass;
            const double bAccY =
                (-0.5 * bDensity * bDragArea * bSpeed * ballistic.velocityY) / ballistic.mass
                - input.gravity;

            ballistic.velocityX += bAccX * input.timestep;
            ballistic.velocityY += bAccY * input.timestep;
            ballistic.x += ballistic.velocityX * input.timestep;
            ballistic.altitude += ballistic.velocityY * input.timestep;
            ballistic.time += input.timestep;

            if (ballistic.altitude <= 0.0) {
                ballistic.altitude = 0.0;
                ballisticLanded = true;
                ballisticLandingTime = ballistic.time;
                ballisticLandingSpeed = hypot(ballistic.velocityX, ballistic.velocityY);
            }

            ballisticCsv << ballistic.time << ',' << ballistic.x << ',' << ballistic.altitude << ','
                         << ballistic.velocityX << ',' << ballistic.velocityY << '\n';
        }
    }

    csv.close();
    ballisticCsv.close();

    const double touchdownSpeed =
        hypot(rocket.velocityX, rocket.velocityY);

    cout << "\nFinal result\n";
    cout << "Touchdown time: " << rocket.time << " s\n";
    cout << "Horizontal touchdown speed: "
        << abs(rocket.velocityX) << " m/s\n";
    cout << "Vertical touchdown speed: "
        << abs(rocket.velocityY) << " m/s\n";
    cout << "Total touchdown speed: "
        << touchdownSpeed << " m/s\n";
    cout << "Horizontal landing error: "
        << abs(rocket.x - input.landingPlatformPosition) << " m\n";
    cout << "Remaining propellant: "
        << rocket.mass - input.dryMass << " kg\n";
    cout << "\nUncontrolled rocket (no engine, fins or gas)\n";
    if (ballisticLanded) {
        cout << "Impact time: " << ballisticLandingTime << " s\n";
        cout << "Impact x-position: " << ballistic.x << " m ("
            << abs(ballistic.x - input.landingPlatformPosition) << " m from the pad)\n";
        cout << "Impact speed: " << ballisticLandingSpeed << " m/s\n";
    } else {
        cout << "Still airborne when the controlled landing finished.\n";
    }
    cout << "\nGrid fins: " << (input.useGridFins ? "ON" : "OFF")
        << ", cold gas: " << (input.useColdGas ? "ON" : "OFF");
    if (input.useColdGas)
        cout << " (" << input.coldGasMass - coldGasRemaining << " kg used)";
    cout << "\n";

    if (checkLandingSuccess(rocket, input)) {
        cout << "SUCCESS: safe 2D landing.\n";
    }

    return 0;



}

bool checkLandingSuccess(
    const RocketState& rocket,
    const Inputs& input
) {
    const bool adequateAltitude = abs(rocket.altitude - input.Target_altitude) <= 0.1;

    const bool adequateHorizontalPosition = abs(rocket.x - input.landingPlatformPosition) <=
        input.maxLandingPositionError;

    const bool adequateHorizontalSpeed = abs(rocket.velocityX) <= input.maxSafeHorizontalSpeed;

    const bool adequateVerticalSpeed = abs(rocket.velocityY) <= input.maxSafeTouchdownSpeed;

    const bool fuelAvailable = rocket.mass > input.dryMass;

    if (!adequateAltitude)
        cout << "FAILED: Target altitude not reached\n";

    if (!adequateHorizontalPosition)
        cout << "FAILED: Landing platform was missed\n";

    if (!adequateHorizontalSpeed)
        cout << "FAILED: Horizontal touchdown speed too high\n";

    if (!adequateVerticalSpeed)
        cout << "FAILED: Vertical touchdown speed too high\n";

    if (!fuelAvailable)
        cout << "FAILED: Propellant exhausted before landing\n";

    return adequateAltitude && adequateHorizontalPosition &&
        adequateHorizontalSpeed && adequateVerticalSpeed &&
        fuelAvailable;
}

double degreesToRadians(double angleDegrees) {
    double radians = angleDegrees * pi / 180.0;
    return radians;
}

bool loadInputsFromCSV(
    const string& filename,
    Inputs& input,
    double& startTime,
    double& entrySpeed,
    double& entryAngleDeg,
    double& startX,
    double& initialAltitude
) {
    ifstream file(filename);
    if (!file.is_open()) {
        return false;
    }

    auto trim = [](string& s) {
        const auto first = s.find_first_not_of(" \t\r\n");
        if (first == string::npos) {
            s.clear();
            return;
        }
        const auto last = s.find_last_not_of(" \t\r\n");
        s = s.substr(first, last - first + 1);
    };

    string line;
    while (getline(file, line)) {
        trim(line);
        if (line.empty() || line[0] == '#') continue;

        stringstream ss(line);
        string param, valStr;
        if (!getline(ss, param, ',')) continue;
        if (!getline(ss, valStr, ',')) continue;
        trim(param);
        trim(valStr);
        if (param == "parameter" || param.empty()) continue;

        try {
            const double val = stod(valStr);
            if      (param == "gravity")                input.gravity = val;
            else if (param == "seaLevelDensity")        input.seaLevelDensity = val;
            else if (param == "scaleHeight")            input.scaleHeight = val;
            else if (param == "dryMass")                input.dryMass = val;
            else if (param == "initialPropellant")      input.initialPropellant = val;
            else if (param == "referenceArea")          input.referenceArea = val;
            else if (param == "dragCoefficient")        input.dragCoefficient = val;
            else if (param == "specificImpulse")        input.specificImpulse = val;
            else if (param == "controllerResponseTime") input.controllerResponseTime = val;
            else if (param == "targetDecentDecel")      input.targetDecentDecel = val;
            else if (param == "maxThrust")              input.maxThrust = val;
            else if (param == "minThrust")              input.minThrust = val;
            else if (param == "timestep")               input.timestep = val;
            else if (param == "burnmargin")             input.burnmargin = val;
            else if (param == "maxSafeTouchdownSpeed")  input.maxSafeTouchdownSpeed = val;
            else if (param == "maxSafeHorizontalSpeed") input.maxSafeHorizontalSpeed = val;
            else if (param == "maxLandingPositionError")input.maxLandingPositionError = val;
            else if (param == "startTime")              startTime = val;
            else if (param == "initialAltitude")        initialAltitude = val;
            else if (param == "entrySpeed")             entrySpeed = val;
            else if (param == "entryAngleDeg")          entryAngleDeg = val;
            else if (param == "startX")                 startX = val;
        } catch (...) {
            // Ignore malformed numeric rows
        }
    }

    return true;
}

void calculateController(
    RocketState& rocket,
    const Inputs& input,
    double drag_x,
    double drag_y,
    double dynamicPressure,
    bool landingBurnStarted,
    double& coldGasRemaining,
    double& thrust,
    double& thrust_x,
    double& thrust_y,
    Actuators& act
) {
    thrust = 0.0;
    thrust_x = 0.0;
    thrust_y = 0.0;
    act = Actuators{};

    const bool engineActive = landingBurnStarted && rocket.mass > input.dryMass;

    // Nothing to do: engine off and both optional actuators switched off.
    if (!engineActive && !input.useGridFins && !input.useColdGas) {
        return;
    }

    // Lateral axis of the rocket (perpendicular to its axis); +x when the rocket is upright.
    double lateral_x = sin(rocket.angle);
    double lateral_y = -cos(rocket.angle);

    // E1: horizontal PD controller (now also runs during the coast when fins/gas are on).
    const double ax_command =
        input.kpX * (input.landingPlatformPosition - rocket.x) +
        input.kdX * (0.0 - rocket.velocityX);

    // Horizontal force the actuators must supply, beyond drag.
    const double force_x_required = rocket.mass * ax_command - drag_x;

    // ---- Grid fins: first choice, free and always available while there is airflow ----
    if (input.useGridFins) {
        const double finMax = dynamicPressure * input.finArea *
            input.finLiftSlope * input.finMaxDeflection;
        act.finForce = clamp(force_x_required * lateral_x, -finMax, finMax);
        act.finX = act.finForce * lateral_x;
        act.finY = act.finForce * lateral_y;
    }

    // ---- Main engine with thrust-vector control (only during the landing burn) ----
    if (engineActive) {
        const double desiredVelocityY = -min(20.0,
            sqrt(2.0 * input.targetDecentDecel * max(rocket.altitude, 0.0))
        );

        // E2: vertical PD controller.
        const double ay_command =
            input.kpY * (input.Target_altitude - rocket.altitude) +
            input.kdY * (desiredVelocityY - rocket.velocityY);

        // E3-E4: required thrust-vector components (after the fins' share).
        const double thrust_x_required = force_x_required - act.finX;
        const double thrust_y_required =
            rocket.mass * (ay_command + input.gravity) - drag_y - act.finY;

        // E5: required thrust magnitude.
        const double requiredThrust = sqrt(
            thrust_x_required * thrust_x_required +
            thrust_y_required * thrust_y_required
        );

        // E7: requested thrust angle, in radians.
        const double requiredAngle = atan2(thrust_y_required, thrust_x_required);

        // E8: rotate only as far as the angular-rate limit permits.
        double angleDifference = requiredAngle - rocket.angle;
        angleDifference = atan2(sin(angleDifference), cos(angleDifference));

        const double maximumAngleChange = input.maxAngularRate * input.timestep;

        rocket.angle += clamp(
            angleDifference,
            -maximumAngleChange,
            maximumAngleChange
        );

        // E6: constrain thrust to engine limits.
        thrust = clamp(requiredThrust, input.minThrust, input.maxThrust);

        // B1-B2: actual thrust components use the rate-limited angle.
        thrust_x = thrust * cos(rocket.angle);
        thrust_y = thrust * sin(rocket.angle);
    }

    // ---- Cold gas thrusters: fire only for what fins and engine did not deliver ----
    if (input.useColdGas && coldGasRemaining > 0.0) {
        lateral_x = sin(rocket.angle);
        lateral_y = -cos(rocket.angle);

        const double residual =
            (force_x_required - act.finX - thrust_x) * lateral_x;

        double gasForce = clamp(residual, -input.coldGasMaxForce, input.coldGasMaxForce);

        if (abs(gasForce) < input.coldGasDeadband) {
            gasForce = 0.0;
        }

        // Limit by the gas that is left.
        double gasUsed = abs(gasForce) / (input.coldGasIsp * input.gravity) * input.timestep;
        if (gasUsed > coldGasRemaining) {
            gasForce *= coldGasRemaining / gasUsed;
            gasUsed = coldGasRemaining;
        }
        coldGasRemaining -= gasUsed;

        act.gasForce = gasForce;
        act.gasX = gasForce * lateral_x;
        act.gasY = gasForce * lateral_y;
    }
}
