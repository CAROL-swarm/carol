# Gurobi backend

`GurobiSolver` implements [`Solver`](../Solver.kt) with the Gurobi optimizer. It solves the local and
pairwise ADMM subproblems (see the [solver README](../README.md)) as quadratic programs, and it is built
for speed across many rounds: each QP model is built once and afterwards only its numbers are updated.

## Usage

```kotlin
val env = defaultGurobiEnv(logEnabled = false)   // uses the license supplied at runtime
val solver = GurobiSolver(settings, env)
// pass `solver` as the Solver context of admmEntrypoint ...
solver.dispose()                                  // first the solver's models
env.dispose()                                     // then the environment
```

- One `GRBEnv` can be shared by the solvers of many devices (starting an environment is the costly
  part and may take a license token), as long as they are **never used concurrently**: `GRBEnv` is not
  thread-safe.
- `onLocalNoSolution` / `onPairwiseNoSolution` (`QpNoSolutionListener`) are notified when a solve ends
  without a solution, so experiments can count degraded steps.

## Model lifecycle

Building a Gurobi model (`addVar`, `addConstr`) is expensive; changing numbers in it (`chgCoeff`, `RHS`,
bounds) is cheap. The backend therefore separates the two:

1. **Install, once.** `LocalQP.create` / `PairwiseQP.create` add the decision variables and, for each
   control function, call `model.install(controlFunction, self, other)`
   ([`GRBFormulaInstaller.kt`](GRBFormulaInstaller.kt)). This compiles the function into a
   solver-independent formula, creates its slack variable if it declares a `slackWeight`, maps each
   decision slot to a `GRBVar`, and adds the constraint with placeholder coefficients. From now on the
   model topology is frozen.
2. **Update, every iteration.** Each `InstalledControlConstraint.update` evaluates the formula against
   the current state and pushes the numbers into the model (`RHS` and `chgCoeff`, or `QCRHS` for
   quadratic constraints). Variable bounds (`±maxSpeed`) and the warm start (current control) are
   refreshed too, then the objective is rebuilt and the model is optimized.

`GurobiSolver` keeps one model per **set of control-function names**: calling `setup*` again with the
same names only re-synchronizes the installed functions (`syncByName` in `ControlFunctionSync.kt`); a
different set selects or builds another model. Parameters baked in at installation (`eta`, `range`,
`slackWeight`, ...) come from the first instance installed under a name: give functions with different
parameters different names.

## The QPs

**`LocalQP`** — variables `u` (bounded by `±maxSpeed`), one slack per soft control function:

```text
minimize  ‖u − u_nom‖² + Σ_k w_k s_k² + (rhoADMM/2) Σ_j ‖u − (z_ij^i − y_ij^i)‖²
subject to the installed local CLFs and CBFs
```

**`PairwiseQP`** — variables `z_i`, `z_j` (each bounded by its robot's `±maxSpeed`):

```text
minimize  (rhoADMM/2) ‖z_i − (u_i + y_i)‖² + (rhoADMM/2) ‖z_j − (u_j + y_j)‖² + Σ_k w_k s_k²
subject to the installed pairwise CBFs
```

Both models also carry a model-level slack (`slack_localQP`, `slack_pairwiseQP`) weighted by
`rhoSlack`; no constraint references it, so it is always zero.

## When there is no solution

- `LocalQP` returns the device's previous control; `PairwiseQP` returns the two current controls.
  The CLF/CBF guarantees do not hold for that step, so the listener is notified with the Gurobi status.
- `optimizeWithDiagnostics` (`GRBQpSupport.kt`):
  - on `INFEASIBLE`, computes the IIS, writes it to `logging/localModel.ilp` or
    `logging/commonModel.ilp`, and logs the constraints involved;
  - on `INF_OR_UNBD`, disables dual reductions and solves again to get the definitive status.

## License

No Gurobi license is bundled. `defaultGurobiEnv` (`LicenseUtils.kt`) uses Web License Service
credentials when `GRB_WLSACCESSID`, `GRB_WLSSECRET` and `GRB_LICENSEID` are all set; otherwise Gurobi
finds the license itself (`GRB_LICENSE_FILE`, then its default locations). If none is found it throws an
`IllegalStateException` explaining how to provide one. To configure the environment differently (compute
server, custom parameters), build your own `GRBEnv` and pass it to `GurobiSolver`.

## Logging and debugging

With `QpSettings.logEnabled`, every new model calls `setupLogger()` (`GRBLogger.kt`), which writes
`logging/debug_model.lp` and `logging/debug_model.mps` and sends Gurobi's output to `logging/gurobi.log`.
`debugLoggerCLFCBF()` prints a solved model in detail (variables, constraints with slacks and duals,
objective).

## Files

| File | Content |
|---|---|
| `GurobiSolver.kt` | the `Solver` implementation; caches models by control-function names |
| `LocalQP.kt`, `PairwiseQP.kt` | reusable local and pairwise models: creation, update, objective, solve |
| `GRBFormulaInstaller.kt` | installs a compiled control function as a Gurobi constraint |
| `InstalledControlConstraint.kt` | handle that refreshes an installed constraint's numbers |
| `ControlFunctionSync.kt` | `syncByName`: resyncs installed control functions with the current ones |
| `GRBCommon.kt` | `GRBVector` and expression helpers (`addRhoNorm2Sq`, ...) |
| `GRBQpSupport.kt` | bounds and warm start, slack penalties, `optimizeWithDiagnostics`, reading the result |
| `QpNoSolutionListener.kt` | callback for solves without a solution |
| `LicenseUtils.kt` | `defaultGurobiEnv` |
| `GRBLogger.kt` | model/log file output and IIS writing |

The simulation module has its own Gurobi-backed `Solver`, `SolverProperty`, which uses `LocalQP` and
`PairwiseQP` directly and records no-solution counts as molecules.
