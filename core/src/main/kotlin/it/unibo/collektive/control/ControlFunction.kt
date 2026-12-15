package it.unibo.collektive.control

import it.unibo.collektive.control.dsl.CompiledFormula

/**
 * A control function (CLF or CBF) expressed as a solver-independent constraint.
 *
 * [compile] builds the formula once into a [CompiledFormula]: its variable structure is fixed, while
 * numeric coefficients and right-hand side are re-evaluated from the current state whenever a solver
 * asks for them.  Solver backends (Gurobi, projections, ...) consume the compiled formula, so control
 * functions never depend on a specific solver.
 */
interface ControlFunction {

    /** Unique identifier, used to name the generated constraint and to match functions across rounds. */
    val name: String

    /**
     * Penalty weight applied to the slack variable in the QP objective, or `null` when this control
     * function should not introduce/use its own slack.
     */
    val slackWeight: Double?

    /**
     * Compiles this control function into a solver-independent formula.
     *
     * @param dimensions size of each endpoint decision vector.
     * @param pairwise whether the neighbor decision vector is available: `false` in single-device QPs
     * (the decision is the local control `u`), `true` in pairwise QPs (decisions `z_i` and `z_j`).
     * @return the compiled formula, whose numeric rows can be evaluated at runtime.
     */
    fun compile(dimensions: Int, pairwise: Boolean): CompiledFormula

    /**
     * Refreshes runtime data from another instance with the same compiled structure.
     *
     * Default implementation is a no-op; dynamic control functions can override it to swap
     * providers or other mutable parameters without recompiling.
     */
    fun syncFrom(other: ControlFunction) = Unit
}
