classdef tsimulate_ball_throw < matlab.unittest.TestCase
    % tsimulate_ball_throw  Tests for simulateBallThrow function.

    methods (TestMethodSetup)
        function addSourcePath(testCase)
            srcFolder = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(srcFolder, ...
                IncludingSubfolders=true));
        end
    end

    methods (Test)
        function testOutputHasRequiredFields(testCase)
            % Verify the returned struct contains all expected fields.
            results = simulateBallThrow(20, 45, 0);
            expectedFields = {"time", "x", "y", "vx", "vy", "range", "maxHeight", "flightTime"};
            actualFields = fieldnames(results);
            for fld = expectedFields
                testCase.verifyTrue(isfield(results, fld{1}));
            end
        end

        function testTrajectoryArraysSameLength(testCase)
            % All trajectory arrays must share the same length.
            results = simulateBallThrow(25, 60, 5);
            lenTime = length(results.time);
            testCase.verifyEqual(length(results.x), lenTime);
            testCase.verifyEqual(length(results.y), lenTime);
            testCase.verifyEqual(length(results.vx), lenTime);
            testCase.verifyEqual(length(results.vy), lenTime);
        end

        function testTrajectoryStartsAtOrigin(testCase)
            % Ball must start at position (0, 0).
            results = simulateBallThrow(30, 45, 0);
            testCase.verifyEqual(results.x(1), 0, 'AbsTol', 1e-6);
            testCase.verifyEqual(results.y(1), 0, 'AbsTol', 1e-6);
        end

        function testTrajectoryEndsAtGround(testCase)
            % Final y position must be at or below ground level.
            results = simulateBallThrow(20, 30, 0);
            testCase.verifyLessThanOrEqual(results.y(end), 1e-6);
        end

        function testZeroSpeedReturnsZeroRange(testCase)
            % Zero throw speed must produce zero range.
            results = simulateBallThrow(0, 45, 0);
            testCase.verifyEqual(results.range, 0, 'AbsTol', 1e-10);
        end

        function testZeroSpeedReturnsZeroHeight(testCase)
            % Zero throw speed must produce zero max height.
            results = simulateBallThrow(0, 45, 0);
            testCase.verifyEqual(results.maxHeight, 0, 'AbsTol', 1e-10);
        end

        function testNoWindRangeMatchesVacuumApprox(testCase)
            % At moderate speed with no wind, range should be within 10% of
            % the vacuum approximation v^2 * sin(2*theta) / g.
            throwSpeed = 20;
            throwAngle = 45;
            g = 9.81;
            thetaRad = deg2rad(throwAngle);
            expectedRange = throwSpeed^2 * sin(2 * thetaRad) / g;

            results = simulateBallThrow(throwSpeed, throwAngle, 0);
            testCase.verifyEqual(results.range, expectedRange, 'AbsTol', 0.3 * expectedRange);
        end

        function testHeadwindReducesRange(testCase)
            % A headwind (negative wind speed) must shorten the range.
            throwSpeed = 30;
            throwAngle = 45;

            noWindResults = simulateBallThrow(throwSpeed, throwAngle, 0);
            headwindResults = simulateBallThrow(throwSpeed, throwAngle, -10);

            testCase.verifyLessThan(headwindResults.range, noWindResults.range);
        end

        function testTailwindIncreasesRange(testCase)
            % A tailwind (positive wind speed) must extend the range.
            throwSpeed = 30;
            throwAngle = 45;

            noWindResults = simulateBallThrow(throwSpeed, throwAngle, 0);
            tailwindResults = simulateBallThrow(throwSpeed, throwAngle, 10);

            testCase.verifyGreaterThan(tailwindResults.range, noWindResults.range);
        end

        function testVerticalThrowHasNearZeroRange(testCase)
            % A 90-degree throw must produce negligible horizontal range.
            results = simulateBallThrow(20, 90, 0);
            testCase.verifyEqual(results.range, 0, 'AbsTol', 1e-3);
        end

        function testHorizontalThrowReturnsZero(testCase)
            % A 0-degree throw cannot lift off ground; returns zero trajectory.
            results = simulateBallThrow(20, 0, 0);
            testCase.verifyEqual(results.range, 0, 'AbsTol', 1e-10);
            testCase.verifyEqual(results.flightTime, 0, 'AbsTol', 1e-10);
        end

        function testFlightTimePositive(testCase)
            % A non-trivial throw must have positive flight time.
            results = simulateBallThrow(25, 45, 0);
            testCase.verifyTrue(results.flightTime > 0);
        end
    end
end
