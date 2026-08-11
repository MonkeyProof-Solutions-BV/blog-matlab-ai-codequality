classdef test_simulate_ball_throw < matlab.unittest.TestCase

    methods (Test)

        function testZeroWindNoDragApproximation(testCase)
            v0 = 10;
            theta = 45;
            wind = 0;

            results = simulate_ball_throw(v0, theta, wind);

            g = 9.81;
            expectedRange = v0^2 * sind(2*theta) / g;
            expectedFlightTime = 2 * v0 * sind(theta) / g;

            rangeOk = abs(results.range - expectedRange) / expectedRange < 0.1;
            testCase.verifyTrue(rangeOk, ...
                sprintf('Range %.2f should be within 10%% of %.2f', results.range, expectedRange));

            timeOk = abs(results.flightTime - expectedFlightTime) / expectedFlightTime < 0.1;
            testCase.verifyTrue(timeOk, ...
                sprintf('Flight time %.4f should be within 10%% of %.4f', results.flightTime, expectedFlightTime));
        end

        function testHeadwindReducesRange(testCase)
            v0 = 30;
            theta = 45;

            resultsNoWind = simulate_ball_throw(v0, theta, 0);
            resultsHeadwind = simulate_ball_throw(v0, theta, -10);

            testCase.verifyTrue(resultsHeadwind.range < resultsNoWind.range, ...
                'Headwind should reduce range');
        end

        function testTailwindIncreasesRange(testCase)
            v0 = 30;
            theta = 45;

            resultsNoWind = simulate_ball_throw(v0, theta, 0);
            resultsTailwind = simulate_ball_throw(v0, theta, 10);

            testCase.verifyTrue(resultsTailwind.range > resultsNoWind.range, ...
                'Tailwind should increase range');
        end

        function testZeroSpeedReturnsZero(testCase)
            results = simulate_ball_throw(0, 45, 0);

            testCase.verifyTrue(results.range == 0, 'Range should be 0');
            testCase.verifyTrue(results.maxHeight == 0, 'MaxHeight should be 0');
            testCase.verifyTrue(results.flightTime == 0, 'FlightTime should be 0');
        end

        function testVerticalThrow(testCase)
            results = simulate_ball_throw(30, 90, 0);

            testCase.verifyTrue(abs(results.range) < 1, ...
                'Vertical throw should have near-zero horizontal range');
        end

        function testHorizontalThrow(testCase)
            results = simulate_ball_throw(30, 0, 0);

            testCase.verifyTrue(abs(results.range) < 1, ...
                'Horizontal throw from ground should land near origin');
        end

        function testOutputStructFields(testCase)
            results = simulate_ball_throw(30, 45, 0);

            expectedFields = {'time', 'x', 'y', 'vx', 'vy', 'range', 'maxHeight', 'flightTime'};
            actualFields = fieldnames(results);

            for i = 1:length(expectedFields)
                testCase.verifyTrue(any(strcmp(actualFields, expectedFields{i})), ...
                    sprintf('Missing field: %s', expectedFields{i}));
            end
        end

        function testOutputArraysSameLength(testCase)
            results = simulate_ball_throw(30, 45, 0);

            n = length(results.time);
            testCase.verifyTrue(length(results.x) == n, 'x array length mismatch');
            testCase.verifyTrue(length(results.y) == n, 'y array length mismatch');
            testCase.verifyTrue(length(results.vx) == n, 'vx array length mismatch');
            testCase.verifyTrue(length(results.vy) == n, 'vy array length mismatch');
        end

        function testTrajectoryStartsAtOrigin(testCase)
            results = simulate_ball_throw(30, 45, 0);

            testCase.verifyTrue(results.x(1) == 0, 'First x should be 0');
            testCase.verifyTrue(results.y(1) == 0, 'First y should be 0');
        end

        function testTrajectoryEndsAtGround(testCase)
            results = simulate_ball_throw(30, 45, 0);

            testCase.verifyTrue(results.y(end) <= 1e-6, ...
                'Final y should be at or near ground level');
        end

    end
end
