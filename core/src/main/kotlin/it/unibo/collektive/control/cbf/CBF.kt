package it.unibo.collektive.control.cbf

import it.unibo.collektive.control.ControlFunction
import it.unibo.collektive.control.dsl.CompiledFormula
import it.unibo.collektive.control.dsl.ConstraintFormula
import it.unibo.collektive.control.dsl.ControlFunctionScope
import it.unibo.collektive.control.dsl.compileFormula

/**
 * Base class for Control Barrier Functions.
 *
 * Subclasses define a symbolic [formula].  The base class compiles that formula once into a
 * solver-independent [CompiledFormula], whose numerical coefficients and RHS are evaluated at runtime.
 *
 * Slack is optional for CBFs: declaring a finite positive [slackWeight] creates a penalized slack
 * variable (soft constraint), while `null` installs the formula as a hard constraint.
 */
abstract class CBF : ControlFunction {

    override val name: String get() = "CBF"

    /** Decay-rate parameter governing how strictly the barrier is enforced. */
    abstract val eta: Double

    /**
     * Name of the constraint generated for this CBF.
     *
     * By default it matches [name], but subclasses can override it when they need to preserve a
     * legacy solver/debug name independently of the control function name.
     */
    protected open val constraintName: String get() = name

    /**
     * Mathematical formula enforced by this CBF.
     *
     * The formula is built once, at compilation.  Any state-dependent value must be
     * represented through [ControlFunctionScope] runtime expressions rather than read eagerly.
     */
    protected abstract fun ControlFunctionScope.formula(): ConstraintFormula

    final override fun compile(dimensions: Int, pairwise: Boolean): CompiledFormula = compileFormula(
        name = constraintName,
        slackName = name,
        dimensions = dimensions,
        pairwise = pairwise,
        requiresSlack = false,
        slackWeight = slackWeight,
    ) {
        formula()
    }
}
