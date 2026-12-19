package it.unibo.collektive.control.dsl.expressions

/**
 * Solver-independent decision variable referenced by a formula.
 *
 * Formulas never see a backend's variable objects: they reference these positional slots, and each
 * solver maps them to its own representation (a `GRBVar` in Gurobi, an array index in a projection).
 */
sealed interface Variable {
    /** Component [index] of the local decision vector: `u` in local QPs, `z_i` in pairwise QPs. */
    data class Self(val index: Int) : Variable

    /** Component [index] of the neighbor decision vector `z_j` (pairwise formulas only). */
    data class Other(val index: Int) : Variable

    /** The formula's own slack, present only when the control function declares a slack weight. */
    data object Slack : Variable
}
