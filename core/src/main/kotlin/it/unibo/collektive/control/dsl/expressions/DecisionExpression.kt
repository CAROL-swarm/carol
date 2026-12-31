package it.unibo.collektive.control.dsl.expressions

/** One static (compile-time constant) coefficient attached to a decision [Variable]. */
internal data class StaticTerm(val variable: Variable, val coefficient: Double)

/**
 * Linear combination of decision variables with static (compile-time) coefficients.
 *
 * `self.u` is a plain [DecisionExpression] where each dimension carries a single term with coefficient
 * `1.0`. Combining decision vectors — e.g. `self.u - other.u` — produces a [DecisionExpression] whose
 * dimensions carry more than one term. Coefficients here are always static: they only ever arise
 * from combining decision vectors with `+`, `-`, or unary `-`. Any *dynamic* scaling of a decision
 * vector must instead go through `dot`, which multiplies by a runtime-evaluated [VectorExpression].
 */
class DecisionExpression internal constructor(internal val components: List<List<StaticTerm>>) {
    /** Number of scalar dimensions represented by this decision expression. */
    val dimensions: Int get() = components.size

    /** Adds two decision expressions dimension by dimension. */
    operator fun plus(other: DecisionExpression): DecisionExpression = combine(other) { left, right -> left + right }

    /** Subtracts one decision expression from another dimension by dimension. */
    operator fun minus(other: DecisionExpression): DecisionExpression =
        combine(other) { left, right -> left + right.map { it.copy(coefficient = -it.coefficient) } }

    /** Negates every term of this decision expression. */
    operator fun unaryMinus(): DecisionExpression =
        DecisionExpression(components.map { component -> component.map { it.copy(coefficient = -it.coefficient) } })

    private fun combine(
        other: DecisionExpression,
        component: (List<StaticTerm>, List<StaticTerm>) -> List<StaticTerm>,
    ): DecisionExpression {
        require(dimensions == other.dimensions) {
            "Decision expression dimension mismatch: $dimensions != ${other.dimensions}"
        }
        return DecisionExpression(components.zip(other.components).map { (left, right) -> component(left, right) })
    }
}

/**
 * Builds a [dimensions]-dimensional decision vector whose component `k` is the unit term of [slot]`(k)`.
 */
internal fun decisionVector(dimensions: Int, slot: (Int) -> Variable): DecisionExpression =
    DecisionExpression(List(dimensions) { index -> listOf(StaticTerm(slot(index), 1.0)) })
