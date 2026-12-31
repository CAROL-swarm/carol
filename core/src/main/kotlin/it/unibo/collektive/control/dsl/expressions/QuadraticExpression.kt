package it.unibo.collektive.control.dsl.expressions

/** One quadratic term attached to two decision variables. */
internal data class QuadraticTerm(val coefficient: Double, val first: Variable, val second: Variable)

/**
 * Quadratic expression with a fixed variable structure.
 *
 * This type intentionally stores only static quadratic coefficients: runtime changes are currently
 * supported on the constraint RHS only.
 */
class QuadraticExpression internal constructor(internal val terms: List<QuadraticTerm>)
