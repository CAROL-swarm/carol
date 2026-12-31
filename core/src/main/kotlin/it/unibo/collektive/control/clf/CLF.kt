package it.unibo.collektive.control.clf

import it.unibo.collektive.control.ControlFunction
import it.unibo.collektive.control.dsl.CompiledFormula
import it.unibo.collektive.control.dsl.ConstraintFormula
import it.unibo.collektive.control.dsl.ControlFunctionScope
import it.unibo.collektive.control.dsl.compileFormula

/**
 * Base class for Control Lyapunov Functions.
 *
 * Subclasses define a symbolic [formula].  The base class compiles that formula once into a
 * solver-independent [CompiledFormula], whose numerical coefficients and RHS are evaluated at runtime.
 *
 * CLFs always require a slack variable (a finite positive [slackWeight]) because goal-reaching
 * constraints may otherwise become infeasible under hard safety constraints.
 *
 * Note that CLF instances may carry dynamic goal information (e.g. a target position that moves).
 * Override [ControlFunction.syncFrom] to keep those runtime providers in sync without recompiling.
 */
abstract class CLF : ControlFunction {

    override val name: String get() = "CLF"

    /** Rate at which the Lyapunov function is forced to decrease toward zero. */
    abstract val convergenceRate: Double

    /**
     * Name of the constraint generated for this CLF.
     */
    protected open val constraintName: String get() = "${name}_CLF"

    /**
     * Mathematical formula enforced by this CLF.
     *
     * The formula is built once, at compilation.  Any state-dependent value must be
     * represented through [ControlFunctionScope] runtime expressions rather than read eagerly.
     */
    protected abstract fun ControlFunctionScope.formula(): ConstraintFormula

    final override fun compile(dimensions: Int, pairwise: Boolean): CompiledFormula = compileFormula(
        name = constraintName,
        slackName = name,
        dimensions = dimensions,
        pairwise = false, // CLFs are always local
        requiresSlack = true,
        slackWeight = slackWeight,
    ) {
        formula()
    }
}
