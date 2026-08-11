function results = simulate_ball_throw(throwSpeed, throwAngleDeg, windSpeed)
%SIMULATE_BALL_THROW Simulate trajectory of a thrown ball with drag and wind.
%
%   results = simulate_ball_throw(throwSpeed, throwAngleDeg, windSpeed)
%
%   Inputs:
%       throwSpeed    - Initial launch speed (m/s)
%       throwAngleDeg - Launch angle above horizontal (degrees)
%       windSpeed     - Horizontal wind speed (m/s, positive=tailwind)
%
%   Output:
%       results - struct with fields: time, x, y, vx, vy, range,
%                 maxHeight, flightTime

    % Internal constants (baseball defaults)
    g = 9.81;
    rho = 1.225;
    Cd = 0.47;
    mass = 0.145;
    radius = 0.037;
    A = pi * radius^2;

    % Handle zero-speed or non-positive angle edge cases
    if throwSpeed <= 0 || throwAngleDeg <= 0 || throwAngleDeg >= 180
        results.time = 0;
        results.x = 0;
        results.y = 0;
        results.vx = 0;
        results.vy = 0;
        results.range = 0;
        results.maxHeight = 0;
        results.flightTime = 0;
        return;
    end

    % Initial conditions
    theta = deg2rad(throwAngleDeg);
    vx0 = throwSpeed * cos(theta);
    vy0 = throwSpeed * sin(theta);
    x0 = 0;
    y0 = 0;

    state0 = [x0; y0; vx0; vy0];

    % ODE options
    opts = odeset(...
        'RelTol', 1e-8, ...
        'AbsTol', 1e-8, ...
        'Events', @groundEvent);

    % Integrate
    [t, state] = ode45(@(t, s) odeFun(t, s, g, rho, Cd, A, mass, windSpeed), ...
        [0, Inf], state0, opts);

    % Extract trajectory
    results.time = t;
    results.x = state(:, 1);
    results.y = state(:, 2);
    results.vx = state(:, 3);
    results.vy = state(:, 4);
    results.range = state(end, 1);
    results.maxHeight = max(state(:, 2));
    results.flightTime = t(end);
end


function dsdt = odeFun(~, s, g, rho, Cd, A, mass, windSpeed)
    % ODE: m*dv/dt = F_gravity + F_drag

    vx = s(3);
    vy = s(4);

    % Relative velocity (ball velocity minus wind)
    vrelx = vx - windSpeed;
    vrel = sqrt(vrelx^2 + vy^2);

    % Drag force
    if vrel > 0
        FdragX = -0.5 * rho * Cd * A * vrel * vrelx;
        FdragY = -0.5 * rho * Cd * A * vrel * vy;
    else
        FdragX = 0;
        FdragY = 0;
    end

    % Accelerations
    ax = FdragX / mass;
    ay = -g + FdragY / mass;

    dsdt = [s(3); s(4); ax; ay];
end


function [value, isterminal, direction] = groundEvent(~, s)
    % Stop integration when ball crosses ground (y <= 0)
    value = s(2);
    isterminal = 1;
    direction = -1;
end
