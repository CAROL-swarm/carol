package it.unibo.collektive.control.dsl

import it.unibo.collektive.control.dsl.expressions.AffineExpression
import it.unibo.collektive.control.dsl.expressions.QuadraticExpression
import it.unibo.collektive.control.dsl.expressions.RuntimeScalar

/**
 * Direction of an inequality, independent of any solver backend.
 */
enum class Sense {
    /** `lhs <= rhs`. */
    LESS_EQUAL,

    /** `lhs >= rhs`. */
    GREATER_EQUAL,
}

/**
 * Common contract for a formula declared by a control function.
 *
 * The left-hand side is represented by concrete subtypes because linear and quadratic constraints
 * are handled differently by solvers.  The right-hand side is always a runtime scalar so it can be
 * recomputed from the current state.
 *
 * Formulas are built with the infix constraint builders exposed by [ControlFunctionScope]
 * (`lessThanOrEqualTo` / `greaterThanOrEqualTo`).
 */
sealed interface ConstraintFormula {
    /** Direction of the inequality represented by this formula. */
    val sense: Sense

    /** Scalar expression evaluated as the right-hand side of the constraint. */
    val rightHandSide: RuntimeScalar
}

/**
 * Formula whose left-hand side is affine in the decision variables.
 *
 * Dynamic coefficients and constants are allowed: they are evaluated from [FormulaRuntime].
 */
class LinearConstraintFormula internal constructor(
    /** Affine left-hand side. */
    val leftHandSide: AffineExpression,

    /** Direction of the linear inequality. */
    override val sense: Sense,

    /** Runtime right-hand side. */
    override val rightHandSide: RuntimeScalar,
) : ConstraintFormula

/**
 * Formula whose left-hand side is quadratic in the decision variables.
 *
 * The quadratic structure is fixed at compilation time.  The current implementation supports a
 * runtime right-hand side, which is enough for constraints such as maximum speed norms.
 */
class QuadraticConstraintFormula internal constructor(
    /** Quadratic left-hand side. */
    val leftHandSide: QuadraticExpression,

    /** Direction of the quadratic inequality. */
    override val sense: Sense,

    /** Runtime right-hand side. */
    override val rightHandSide: RuntimeScalar,
) : ConstraintFormula
