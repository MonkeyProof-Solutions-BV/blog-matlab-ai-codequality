function results = simulateBallThrow(throwSpeed, throwAngleDeg, windSpeed)
%simulateBallThrow Simulate the trajectory of a thrown ball with drag and wind.
%
%   results = simulateBallThrow(throwSpeed, throwAngleDeg, windSpeed) returns
%   a struct containing the trajectory data for a ball thrown with the given
%   speed and angle under the specified horizontal wind condition.
%
%   Input arguments:
%     throwSpeed    - Initial launch speed in m/s (non-negative scalar)
%     throwAngleDeg - Launch angle above horizontal in degrees (scalar)
%     windSpeed     - Horizontal wind speed in m/s (scalar, positive = tailwind)
%
%   Output:
%     results - Struct with fields:
%       time       - Time vector (s)
%       x          - Horizontal position (m)
%       y          - Vertical position (m)
%       vx         - Horizontal velocity (m/s)
%       vy         - Vertical velocity (m/s)
%       range      - Total horizontal distance (m)
%       maxHeight  - Maximum height reached (m)
%       flightTime - Total time of flight (s)

    arguments
        throwSpeed (1, 1) {mustBeNumeric, mustBeNonnegative, mustBeReal}
        throwAngleDeg (1, 1) {mustBeNumeric, mustBeReal}
        windSpeed (1, 1) {mustBeNumeric, mustBeReal}
    end

    % Named constants for ODE solver tolerances
    odeRelTol = 1e-8;
    odeAbsTol = 1e-8;

    % Handle zero-speed or non-positive launch angle edge case
    if throwSpeed == 0 || sin(deg2rad(throwAngleDeg)) <= 0
        results.time = 0;
        results.x = 0;
        results.y = 0;
        results.vx = 0;
        results.vy = 0;
        results.range = 0;
        results.maxHeight = 0;
        results.flightTime = 0;
    else
        % Physics constants (baseball defaults)
        g = 9.81;
        rho = 1.225;
        Cd = 0.47;
        mass = 0.145;
        radius = 0.037;
        crossSection = pi*radius^2;

        % Convert angle to radians
        thetaRad = deg2rad(throwAngleDeg);

        % Initial state: [x; y; vx; vy]
        v0x = throwSpeed*cos(thetaRad);
        v0y = throwSpeed*sin(thetaRad);
        state0 = [0; 0; v0x; v0y];

        % ODE parameters struct
        odeParams = struct('grav', g, 'airRho', rho, ...
            'dragCoeff', Cd, 'crossArea', crossSection, ...
            'ballMass', mass, 'wSpeed', windSpeed);

        % Configure ODE options
        odeOpts = odeset( ...
            'RelTol', odeRelTol, ...
            'AbsTol', odeAbsTol, ...
            'Events', @(t, state) groundEvent(t, state));

        % Solve ODE
        [tSol, stateSol, tEvent, stateEvent] = ode45( ...
            @(t, state) ballOde(t, state, odeParams), ...
            [0, Inf], state0, odeOpts);

        % Append event point for precise ground impact
        tSol = [tSol; tEvent];
        stateSol = [stateSol; stateEvent];

        % Extract trajectory
        xPos = stateSol(:, 1);
        yPos = stateSol(:, 2);
        vxPos = stateSol(:, 3);
        vyPos = stateSol(:, 4);

        % Compute derived quantities
        ballRange = xPos(end);
        maxHeightVal = max(yPos);
        flightTimeVal = tSol(end);

        % Build output struct
        results.time = tSol;
        results.x = xPos;
        results.y = yPos;
        results.vx = vxPos;
        results.vy = vyPos;
        results.range = ballRange;
        results.maxHeight = maxHeightVal;
        results.flightTime = flightTimeVal;
    end
end

function dstate = ballOde(~, state, params)
    % Compute derivatives for ball trajectory ODE.
    vx = state(3);
    vy = state(4);

    % Relative velocity (ball velocity minus wind velocity)
    vrelX = vx - params.wSpeed;
    vrelY = vy;
    vrelMag = sqrt(vrelX^2 + vrelY^2);

    % Drag force components
    dragFactor = -(params.airRho*params.dragCoeff*params.crossArea*vrelMag)/(2*params.ballMass);
    ax = dragFactor*vrelX;
    ay = -params.grav + (dragFactor*vrelY);

    dstate = [vx; vy; ax; ay];
end

function [value, isterminal, direction] = groundEvent(~, state)
    % Detect when ball crosses ground (y = 0) from above.
    value = state(2);
    isterminal = 1;
    direction = -1;
end
