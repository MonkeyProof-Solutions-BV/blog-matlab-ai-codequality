# Plan: MATLAB Ball Throw Simulation with Drag and Wind

## Goal

Create a MATLAB function that simulates the trajectory of a thrown ball using an ODE solver, accounting for **quadratic air drag** and **horizontal wind**. Add unit tests and verify code quality with CC4M.

---

## Physics Model

The ball's motion is governed by Newton's second law in 2D:

```
m * dv/dt = F_gravity + F_drag
```

Where:

- **Gravity**: `F_gravity = [0, -m*g]`
- **Drag**: `F_drag = -0.5 * rho * Cd * A * |v_rel| * v_rel`
  - `v_rel = v - v_wind` (velocity relative to the air)
  - `v_wind = [windSpeed, 0]` (horizontal wind)
  - `rho` = air density (1.225 kg/m³)
  - `Cd` = drag coefficient (0.47 for a sphere)
  - `A` = cross-sectional area (pi * r²)

State vector: `[x; y; vx; vy]`

The ODE is integrated with `ode45` until the ball hits the ground (`y <= 0`).

---

## File Structure

```
/home/opencode/workspace/
├── simulate_ball_throw.m          # Main function
├── tests/
│   └── test_simulate_ball_throw.m # MATLAB unit tests
├── PLAN.md                        # This file (workspace root)
└── CC4M_violations.txt            # CC4M output (saved after check)
```

---

## Implementation Steps

### Step 1: Write `simulate_ball_throw.m`

**Signature:**

```matlab
function results = simulate_ball_throw(throwSpeed, throwAngleDeg, windSpeed)
```

**Inputs:**

| Parameter | Unit | Description |
|---|---|---|
| `throwSpeed` | m/s | Initial launch speed |
| `throwAngleDeg` | degrees | Launch angle above horizontal |
| `windSpeed` | m/s | Horizontal wind speed (positive = tailwind, negative = headwind) |

**Output:** A struct with fields:

| Field | Description |
|---|---|
| `time` | Time vector |
| `x` | Horizontal positions |
| `y` | Vertical positions |
| `vx` | Horizontal velocities |
| `vy` | Vertical velocities |
| `range` | Total horizontal distance (m) |
| `maxHeight` | Maximum height reached (m) |
| `flightTime` | Total time of flight (s) |

**Internal constants (baseball defaults):**

| Constant | Value | Description |
|---|---|---|
| `g` | 9.81 m/s² | Gravity |
| `rho` | 1.225 kg/m³ | Sea-level air density |
| `Cd` | 0.47 | Drag coefficient (sphere) |
| `mass` | 0.145 kg | Baseball mass |
| `radius` | 0.037 m | Baseball radius |
| `A` | pi * r² | Cross-sectional area |

**Implementation details:**

- Use `ode45` with an event function to stop integration when `y` crosses zero from above (`Direction=-1`, `Terminal=on`)
- Tight tolerances: `RelTol=1e-8`, `AbsTol=1e-8`
- Handle `throwSpeed == 0` as a special case (return zeros, skip ODE)
- Compute `range`, `maxHeight`, `flightTime` from the ODE solution

### Step 2: Write `tests/test_simulate_ball_throw.m`

MATLAB unit test class using `matlab.unittest.TestCase`:

| Test Method | Purpose |
|---|---|
| `testZeroWindNoDragApproximation` | With zero wind, range ≈ `v²·sin(2θ)/g` and flightTime ≈ `2·v·sin(θ)/g` within 5% tolerance (drag is small at moderate speeds) |
| `testHeadwindReducesRange` | Headwind (negative windSpeed) produces shorter range than zero wind |
| `testTailwindIncreasesRange` | Tailwind (positive windSpeed) produces longer range than zero wind |
| `testZeroSpeedReturnsZero` | Zero throwSpeed → zero range, zero maxHeight, zero flightTime |
| `testVerticalThrow` | 90° angle → near-zero horizontal range, symmetric flight |
| `testHorizontalThrow` | 0° angle → ball lands at x ≈ 0 |
| `testOutputStructFields` | Returned struct contains all expected fields (`time`, `x`, `y`, `vx`, `vy`, `range`, `maxHeight`, `flightTime`) |
| `testOutputArraysSameLength` | All trajectory arrays have equal length |
| `testTrajectoryStartsAtOrigin` | First position is (0, 0) |
| `testTrajectoryEndsAtGround` | Final y ≤ 0 (or within tolerance of zero) |

### Step 3: Run Tests

Execute `test_simulate_ball_throw.m` with MATLAB's `runtests` and verify all tests pass.

### Step 4: Run CC4M

Run the `run_cc4m` tool on `simulate_ball_throw.m` and save the violations to `CC4M_violations.txt` as-is (do not fix them).

---

## Design Decisions

1. **Baseball as default ball** — realistic default without requiring extra parameters; extendable later.
2. **Quadratic drag model** — physically accurate for the speed regime of thrown balls.
3. **Event-based ODE termination** — more accurate than post-hoc interpolation; avoids sub-ground simulation.
4. **Positive wind = tailwind** — wind in +x direction pushes ball forward; negative = headwind.
5. **Wind is horizontal only** — matches the requirement specification.

## Risks & Mitigations

| Risk | Mitigation |
|---|---|
| ODE event detection misses ground crossing | Tight tolerances + `Direction=-1` on event function |
| CC4M flags hardcoded constants | Violations saved as-is per instructions |
| Zero-speed edge case causes ODE error | Special-case `throwSpeed == 0` before calling `ode45` |
