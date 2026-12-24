# Solver

This package contains the backends that solve the two optimization subproblems of the distributed
node–edge ADMM loop (`admm/Core.kt`). The ADMM loop only talks to the [`Solver`](Solver.kt) interface, so
the backend is pluggable: pick Gurobi, projections, or any other implementation without touching the loop.

## The two subproblems

At every ADMM iteration each robot `i` solves a **local** (node) problem, and the owner of each edge
`(i, j)` (the endpoint with the smaller id, see `isOwnerOf`) solves a **pairwise** (edge) problem:

```text
local:     u_i = argmin  ‖u − u_nom‖² + Σ_k w_k s_k² + (ρ/2) Σ_j ‖u − (z_ij^i − y_ij^i)‖²
                 s.t.    local CLFs and CBFs (velocity bound, obstacles, goal), with slacks s_k

pairwise:  (z_ij^i, z_ij^j) = argmin  (ρ/2) ‖z_i − (u_i + y_ij^i)‖² + (ρ/2) ‖z_j − (u_j + y_ij^j)‖² + Σ_k w_k s_k²
                              s.t.    pairwise CBFs (collision, communication range)
```

`ρ` is `QpSettings.rhoADMM` and `w_k` is each control function's `slackWeight`. The dual update
`y ← y + u − z` and the residuals are computed by the ADMM loop, not by the solver.

## The `Solver` contract

| Method | Called | Must |
|---|---|---|
| `setupLocalModel(device, localCLFs, localCBFs)` | once per round, before solving | build the local problem the first time; afterwards only resync the control functions (`syncFrom`) |
| `updateAndSolveLocal(device, uNominal, duals, deltaTime)` | once per ADMM iteration | return the new `u_i` (or a fallback control if no solution exists) |
| `setupPairwiseModel(device, otherDevice, pairwiseCBFs)` | for every owned edge, every round | same as `setupLocalModel`, for the edge |
| `updateAndSolvePairwise(device, otherDevice, duals, deltaTime)` | for every owned edge | return the consensus pair `(z_ij^i, z_ij^j)` |

Call the `setup*` methods **unconditionally** every control period: control functions may capture
time-varying providers (a moving obstacle or target), and the setup call is where a backend refreshes
them. Implementations decide internally whether anything has to be built.

## Where constraints come from

Backends never inspect concrete CBF/CLF classes. Every control function compiles to a solver-independent
formula (see the [DSL README](../control/dsl/README.md)):

```kotlin
val compiled = cbf.compile(dimensions = 2, pairwise = true)          // once
val row = (compiled as CompiledLinear).evaluate(                       // every iteration
    FormulaRuntime(device, otherDevice, settings, deltaTime),
)
// row.self · z_i + row.other · z_j + row.slack · s  (row.sense)  row.rhs
```

- `CompiledLinear` gives plain numbers (`LinearRow`), so a backend can build its own representation
  (a Gurobi constraint, a halfspace, a slab, ...).
- `CompiledQuadratic` gives a fixed quadratic form plus a runtime right-hand side (e.g. `‖u‖² ≤ u_max²`).
- `slackWeight != null` means the constraint is soft; CLFs are always soft.

## `QpSettings`

Numerical configuration shared by every backend:

| Setting | Meaning |
|---|---|
| `rhoADMM` | ADMM penalty `ρ` in the consensus terms |
| `rhoResidual` | scaling of the dual residual in the stopping criterion |
| `rhoSlack` | default slack penalty |
| `tolerance` | primal/dual residual thresholds, also used to scale the applied control (`confidence`) |
| `logEnabled` | backend-specific logging |
| `constraintPrefix` | prefix for generated constraint names (currently not read by any backend) |

## Layout

| Path | Content |
|---|---|
| `Solver.kt` | the backend contract |
| `QpSettings.kt` | shared numerical settings |
| [`gurobi/`](gurobi/README.md) | Gurobi backend: reusable QP models, license handling, diagnostics |
| `projections/` | closed-form projection backend (work in progress) |

## Adding a backend

1. Implement `Solver`.
2. In `setup*`, compile the control functions once (`compile(dimensions, pairwise)`) and keep them
   synchronized with the instances passed on later calls (`syncFrom`, matched by `name`).
3. In `updateAndSolve*`, evaluate the compiled formulas with the current `FormulaRuntime` and solve the
   subproblem above.
4. Reject, with a clear error, any constraint the backend cannot solve exactly (e.g. a soft constraint
   where only hard ones are supported) rather than approximating it silently.
5. Never return without a control: on failure, fall back to the previous one and report it.
