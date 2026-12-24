package it.unibo.collektive.control.dsl.expressions

/**
 * One affine term attached to a decision [Variable].
 */
internal data class LinearTerm(val variable: Variable, val coefficient: RuntimeScalar)

/**
 * Affine expression in the decision variables with runtime coefficients.
 *
 * The expression stores linear terms and a runtime constant separately.  The variable structure is
 * fixed when the formula is compiled; coefficients and the constant are re-evaluated from the current
 * `FormulaRuntime` whenever a solver asks for the numeric row.
 */
class AffineExpression internal constructor(
    internal val terms: List<LinearTerm> = emptyList(),
    internal val constant: RuntimeScalar = scalar(0.0),
) {
    /** Adds two affine expressions by concatenating their terms and summing their constants. */
    operator fun plus(other: AffineExpression): AffineExpression =
        AffineExpression(terms + other.terms, constant + other.constant)

    /** Subtracts one affine expression from another. */
    operator fun minus(other: AffineExpression): AffineExpression = this + (-other)

    /** Negates all terms and the constant part of this affine expression. */
    operator fun unaryMinus(): AffineExpression =
        AffineExpression(terms.map { it.copy(coefficient = -it.coefficient) }, -constant)

    internal companion object {
        fun empty(): AffineExpression = AffineExpression()

        fun variable(variable: Variable, coefficient: RuntimeScalar = scalar(1.0)): AffineExpression =
            AffineExpression(listOf(LinearTerm(variable, coefficient)))
    }
}
