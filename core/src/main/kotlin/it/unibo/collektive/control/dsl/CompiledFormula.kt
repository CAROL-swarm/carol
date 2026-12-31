package it.unibo.collektive.control.dsl

import it.unibo.collektive.control.dsl.expressions.AffineExpression
import it.unibo.collektive.control.dsl.expressions.LinearTerm
import it.unibo.collektive.control.dsl.expressions.QuadraticTerm
import it.unibo.collektive.control.dsl.expressions.RuntimeScalar
import it.unibo.collektive.control.dsl.expressions.Variable

/**
 * Numeric value of a linear constraint for the current state:
 * `self·u_self + other·u_other + slack·s  (sense)  rhs`.
 *
 * [other] is all zeros for local formulas; [slack] is zero when the formula has no slack.
 */
class LinearRow(
    val self: DoubleArray,
    val other: DoubleArray,
    val slack: Double,
    val sense: Sense,
    val rhs: Double,
)

/**
 * A control-function formula compiled once into a solver-independent form.
 *
 * The variable structure is fixed at compilation; numeric values are produced on demand from a
 * [FormulaRuntime].  Each solver backend consumes this description in its own way: Gurobi installs it
 * as a reusable constraint, a projection-based solver reads the numeric rows directly.
 */
sealed interface CompiledFormula {
    /** Name of the generated constraint. */
    val name: String

    /** Name of the slack variable, when present. */
    val slackName: String

    /** Objective penalty on the slack variable, or `null` for a hard constraint without slack. */
    val slackWeight: Double?

    /** Direction of the inequality. */
    val sense: Sense
}

/**
 * Compiled formula whose left-hand side is affine in the decision variables.
 */
class CompiledLinear internal constructor(
    override val name: String,
    override val slackName: String,
    override val slackWeight: Double?,
    private val dimensions: Int,
    private val formula: LinearConstraintFormula,
) : CompiledFormula {
    private val coefficientsByVariable: Map<Variable, List<RuntimeScalar>> =
        formula.leftHandSide.terms.groupBy(LinearTerm::variable, LinearTerm::coefficient)

    override val sense: Sense get() = formula.sense

    /** Decision variables appearing on the left-hand side; fixed for the lifetime of this formula. */
    val variables: Set<Variable> get() = coefficientsByVariable.keys

    /**
     * Evaluates the coefficients and the right-hand side (with the constant moved to the right) against [runtime].
     */
    fun evaluate(runtime: FormulaRuntime): LinearRow {
        val self = DoubleArray(dimensions)
        val other = DoubleArray(dimensions)
        var slack = 0.0
        coefficientsByVariable.forEach { (variable, coefficients) ->
            val value = coefficients.sumOf { it.evaluate(runtime) }
            when (variable) {
                is Variable.Self -> self[variable.index] = value
                is Variable.Other -> other[variable.index] = value
                Variable.Slack -> slack = value
            }
        }
        val rhs = formula.rightHandSide.evaluate(runtime) - formula.leftHandSide.constant.evaluate(runtime)
        return LinearRow(self, other, slack, formula.sense, rhs)
    }
}

/**
 * Compiled formula whose left-hand side is a fixed quadratic form (e.g. `‖u‖²`); only the
 * right-hand side changes at runtime.
 */
class CompiledQuadratic internal constructor(
    override val name: String,
    override val slackName: String,
    override val sense: Sense,
    internal val terms: List<QuadraticTerm>,
    private val rightHandSide: RuntimeScalar,
) : CompiledFormula {
    override val slackWeight: Double? = null

    /** Evaluates the right-hand side against [runtime]. */
    fun rhs(runtime: FormulaRuntime): Double = rightHandSide.evaluate(runtime)
}

/**
 * Builds a control-function formula once and validates its slack rules.
 *
 * Slack handling is derived directly from [slackWeight]: a slack variable exists if and only if a
 * weight is declared.  [requiresSlack] additionally forces a weight to be present (CLFs), and
 * quadratic formulas reject slack.
 *
 * @param dimensions size of each endpoint decision vector.
 * @param pairwise whether the neighbor decision vector (`other.u`) is available to the formula.
 */
internal fun compileFormula(
    name: String,
    slackName: String = name,
    dimensions: Int,
    pairwise: Boolean,
    requiresSlack: Boolean,
    slackWeight: Double?,
    buildFormula: ControlFunctionScope.() -> ConstraintFormula,
): CompiledFormula {
    require(slackWeight == null || (slackWeight.isFinite() && slackWeight > 0.0)) {
        "$name declares slackWeight=$slackWeight; slack weights must be finite and positive"
    }
    require(!requiresSlack || slackWeight != null) {
        "$name requires a slack variable and must declare a finite positive slackWeight"
    }
    val scope = ControlFunctionScope(
        dimensions = dimensions,
        pairwise = pairwise,
        slack = slackWeight?.let { AffineExpression.variable(Variable.Slack) } ?: AffineExpression.empty(),
    )
    return when (val formula = scope.buildFormula()) {
        is LinearConstraintFormula -> CompiledLinear(name, slackName, slackWeight, dimensions, formula)
        is QuadraticConstraintFormula -> {
            require(slackWeight == null) { "$name: slack is not supported on quadratic constraints" }
            CompiledQuadratic(name, slackName, formula.sense, formula.leftHandSide.terms, formula.rightHandSide)
        }
    }
}
