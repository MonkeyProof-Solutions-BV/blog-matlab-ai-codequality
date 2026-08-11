# Plan: MATLAB Ball Throw Simulation with Drag and Wind

## Goal

Create a MATLAB function that simulates the trajectory of a thrown ball using an ODE solver, accounting for **quadratic air drag** and **horizontal wind**. Add class-based unit tests per `matlab.unittest` conventions, then run CC4M and save violations.

---

## Physics Model

Newton's second law in 2D:

```
m * dv/dt = F_gravity + F_drag
```

- **Gravity**: `F_gravity = [0; -m*g]`
- **Drag**: `F_drag = -0.5 * rho * Cd * A * |v_rel| * v_rel`
  - `v_rel = v - v_wind` where `v_wind = [windSpeed; 0]`
  - `rho` = 1.225 kg/m³, `Cd` = 0.47, `A` = pi*r²

State vector: `[x; y; vx; vy]`, integrated with `ode45`, terminated by event function at `y = 0` crossing.

---

## File Structure

```
/home/opencode/workspace/
├── simulate_ball_throw.m          # Main function (workspace root)
├── tests/
│   └── tsimulate_ball_throw.m     # Unit test class (t-prefixed per CC4M convention)
└── CC4M_violations.txt            # CC4M output (saved after check)
```

> **Naming**: Test file uses `t` prefix (`tsimulate_ball_throw.m`) — this is the CC4M / MathWorks convention flagged by the `matlab-review-code` skill. The class inside matches the file name.

---

## Step 1: Write `simulate_ball_throw.m`

### Function Signature

```matlab
function results = simulateBallThrow(throwSpeed, throwAngleDeg, windSpeed)
```

> **Naming**: `simulateBallThrow` — lowerCamelCase verb phrase per MathWorks coding standards.

### Input Validation (`arguments` block)

Per `matlab-validate-function-arguments` skill:

```matlab
arguments
    throwSpeed {mustBeNumeric, mustBeScalar, mustBeNonnegative, mustBeReal}
    throwAngleDeg {mustBeNumeric, mustBeScalar, mustBeReal}
    windSpeed {mustBeNumeric, mustBeScalar, mustBeReal}
end
```

Key decisions from the skill:

- **No class spec** (e.g., no `double`) — a class spec would silently convert `single` → `double` or `char` → ASCII codes. Validators reject without converting.
- **`mustBeReal`** — complex values pass `mustBeNumeric`/`mustBeFinite` silently; explicitly reject them for physical scalars.
- **`mustBeScalar`** — enforces scalar inputs (no reshaping, unlike `(1,1)` size spec which reshapes).

### Output Struct

| Field | Type | Description |
|---|---|---|
| `time` | vector | Time values (s) |
| `x` | vector | Horizontal position (m) |
| `y` | vector | Vertical position (m) |
| `vx` | vector | Horizontal velocity (m/s) |
| `vy` | vector | Vertical velocity (m/s) |
| `range` | scalar | Total horizontal distance (m) |
| `maxHeight` | scalar | Peak height (m) |
| `flightTime` | scalar | Time of flight (s) |

### Implementation Details

1. **Physics constants** (local, hardcoded — baseball defaults):
   - `g = 9.81`, `rho = 1.225`, `Cd = 0.47`, `mass = 0.145`, `radius = 0.037`

2. **Zero-speed edge case**: If `throwSpeed == 0`, return immediately with zero-filled struct (avoids ODE call).

3. **ODE setup**:
   - Initial state: `[0; 0; throwSpeed*cos(theta); throwSpeed*sin(theta)]`
   - `ode45` with `RelTol=1e-8`, `AbsTol=1e-8`
   - Event function: `y = state(2)`, `Terminal=on`, `Direction=-1`

4. **Local functions**:
   - `odeFun(t, state)` — returns derivatives
   - `eventFun(t, state)` — ground impact detection

5. **Code quality** (per `matlab-review-code` skill):
   - H1 help text line present
   - Function terminated with `end`
   - All local functions terminated with `end`
   - LowerCamelCase naming throughout
   - No `eval`, no growing arrays, no shadowed builtins

---

## Step 2: Write `tests/tsimulate_ball_throw.m`

### Test Class Structure

Per `matlab-testing` skill — class-based, inherits from `matlab.unittest.TestCase`, Arrange-Act-Assert pattern, no logic in test methods.

```matlab
classdef tsimulate_ball_throw < matlab.unittest.TestCase
    % tsimulate_ball_throw  Tests for simulateBallThrow function.

    methods (TestClassSetup)
        function addSourcePath(testCase)
            srcFolder = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(srcFolder, ...
                IncludingSubfolders=true));
        end
    end

    methods (Test)
        % ... test methods ...
    end
end
```

### Test Methods

| # | Method | Assertion | Purpose |
|---|--------|-----------|---------|
| 1 | `testOutputHasRequiredFields` | `verifyFields` / `verifyContains` | Returned struct has all 8 expected fields |
| 2 | `testTrajectoryArraysSameLength` | `verifyEqual(length(time), length(x))` etc. | All trajectory arrays share the same length |
| 3 | `testTrajectoryStartsAtOrigin` | `verifyEqual(results.x(1), 0, AbsTol=1e-6)` | Ball starts at origin |
| 4 | `testTrajectoryEndsAtGround` | `verifyLessThanOrEqual(results.y(end), 1e-6)` | Ball lands at or below ground |
| 5 | `testZeroSpeedReturnsZeroRange` | `verifyEqual(results.range, 0, AbsTol=1e-10)` | Zero speed → zero range |
| 6 | `testZeroSpeedReturnsZeroHeight` | `verifyEqual(results.maxHeight, 0, AbsTol=1e-10)` | Zero speed → zero height |
| 7 | `testNoWindRangeMatchesVacuumApprox` | `verifyEqual(range, expected, AbsTol=tol)` | At moderate speed, range within 10% of `v²sin(2θ)/g` |
| 8 | `testHeadwindReducesRange` | `verifyLessThan(headwindRange, noWindRange)` | Negative wind shortens range |
| 9 | `testTailwindIncreasesRange` | `verifyGreaterThan(tailwindRange, noWindRange)` | Positive wind extends range |
| 10 | `testVerticalThrowHasNearZeroRange` | `verifyEqual(results.range, 0, AbsTol=1e-3)` | 90° throw → negligible horizontal range |
| 11 | `testHorizontalThrowLandsNearOrigin` | `verifyLessThan(results.range, 1)` | 0° throw → lands near x=0 |
| 12 | `testFlightTimePositive` | `verifyTrue(results.flightTime > 0)` | Non-trivial throw has positive flight time |

> **Parameterized tests**: Tests 8-9 (headwind/tailwind) could use `TestParameter` with a struct for named cases, but keeping them as separate methods is clearer for the comparison logic.

### Key Testing Conventions (from skill)

- `verify` qualification (not `assert`) — lets all tests run even if one fails
- `AbsTol` on every floating-point comparison — never exact equality for floats
- No `if`/`for`/`try-catch` inside test methods — split into separate methods instead
- `PathFixture` in `TestClassSetup` to add workspace root to path
- Test methods are independent and parallel-safe

---

## Step 3: Run Tests

Execute via MCP tool:

```
run_matlab_test_file on tests/tsimulate_ball_throw.m
```

Verify all 12 tests pass. If any fail, diagnose and fix.

---

## Step 4: Run CC4M and Save Violations

Run `run_cc4m` tool on `simulate_ball_throw.m`. Save the full output to `CC4M_violations.txt` **without fixing** the violations (per user instruction).

Expected CC4M violations (based on reviewing the skill guidelines):

- Magic numbers (physics constants like `9.81`, `0.47`, `0.145`) — not assigned to named constants
- Possibly function length or complexity warnings
- Hardcoded constants that could be parameters

---

## Design Decisions

| Decision | Rationale |
|---|---|
| `arguments` block with validators | Per `matlab-validate-function-arguments` — rejects bad types without silent conversion |
| `mustBeReal` on all numeric inputs | Complex values pass `mustBeNumeric` silently; physical scalars must be real |
| No class spec (no `double`) | Class spec would convert `single`→`double` or `char`→ASCII; validators reject instead |
| `lowerCamelCase` function name | MathWorks convention per `matlab-review-code` skill |
| `t`-prefixed test file | CC4M convention for test file names |
| `PathFixture` in `TestClassSetup` | Skill-recommended pattern for adding source to path |
| `verify` over `assert` | Default qualification — runs all tests even on failure |
| `AbsTol` on float comparisons | Skill mandates tolerance for floating-point values |
| Separate test methods (no parameterization) | Comparison tests (headwind vs no-wind) need two function calls; clearer as separate methods |
| Event-based ODE termination | More accurate than post-hoc interpolation; avoids sub-ground trajectory |

---

## Risks & Mitigations

| Risk | Mitigation |
|---|---|
| ODE event misses ground crossing | Tight tolerances (`1e-8`) + `Direction=-1` ensures detection |
| Zero-speed edge case | Early return with zero-filled struct, no ODE call |
| CC4M flags magic numbers | Violations saved as-is per user instruction |
| Test file path resolution | `PathFixture` in `TestClassSetup` adds workspace root |
