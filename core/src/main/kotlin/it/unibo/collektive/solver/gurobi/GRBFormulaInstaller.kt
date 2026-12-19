package it.unibo.collektive.solver.gurobi

import com.gurobi.gurobi.GRB
import com.gurobi.gurobi.GRBConstr
import com.gurobi.gurobi.GRBLinExpr
import com.gurobi.gurobi.GRBModel
import com.gurobi.gurobi.GRBQConstr
import com.gurobi.gurobi.GRBQuadExpr
import com.gurobi.gurobi.GRBVar
import it.unibo.collektive.control.ControlFunction
import it.unibo.collektive.control.dsl.CompiledLinear
import it.unibo.collektive.control.dsl.CompiledQuadratic
import it.unibo.collektive.control.dsl.FormulaRuntime
import it.unibo.collektive.control.dsl.LinearRow
import it.unibo.collektive.control.dsl.Sense
import it.unibo.collektive.control.dsl.expressions.Variable
import it.unibo.collektive.model.Device
import it.unibo.collektive.solver.QpSettings

/**
 * Compiles [controlFunction] and installs it into this model as one reusable Gurobi constraint.
 *
 * [self] backs the local decision slots and [other], when not `null`, the neighbor ones; a slack
 * variable is created when the function declares a slack weight.  The returned handle refreshes only
 * coefficients and RHS values at every iteration, so the model topology never changes after this call.
 */
internal fun GRBModel.install(
    controlFunction: ControlFunction,
    self: GRBVector,
    other: GRBVector?,
): InstalledControlConstraint {
    val compiled = controlFunction.compile(self.dimensions, pairwise = other != null)
    val slack = compiled.slackWeight?.let {
        addVar(0.0, GRB.INFINITY, 0.0, GRB.CONTINUOUS, "slack_${compiled.slackName}")
    }
    val gurobiVariable: (Variable) -> GRBVar = { variable ->
        when (variable) {
            is Variable.Self -> self[variable.index]
            is Variable.Other -> checkNotNull(other) { "${compiled.name} needs a neighbor" }[variable.index]
            Variable.Slack -> checkNotNull(slack) { "${compiled.name} uses a slack it did not declare" }
        }
    }
    return when (compiled) {
        is CompiledLinear -> {
            val variables = compiled.variables.associateWith(gurobiVariable)
            val leftHandSide = GRBLinExpr().apply { variables.values.forEach { addTerm(0.0, it) } }
            val constraint = addConstr(leftHandSide, compiled.sense.toGurobi(), 0.0, compiled.name)
            InstalledLinearConstraint(slack, compiled.slackWeight, compiled, variables, constraint)
        }
        is CompiledQuadratic -> {
            val leftHandSide = GRBQuadExpr().apply {
                compiled.terms.forEach { addTerm(it.coefficient, gurobiVariable(it.first), gurobiVariable(it.second)) }
            }
            val constraint = addQConstr(leftHandSide, compiled.sense.toGurobi(), 0.0, compiled.name)
            InstalledQuadraticConstraint(compiled, constraint)
        }
    }
}

private fun Sense.toGurobi(): Char = when (this) {
    Sense.LESS_EQUAL -> GRB.LESS_EQUAL
    Sense.GREATER_EQUAL -> GRB.GREATER_EQUAL
}

private fun LinearRow.coefficientOf(variable: Variable): Double = when (variable) {
    is Variable.Self -> self[variable.index]
    is Variable.Other -> other[variable.index]
    Variable.Slack -> slack
}

/**
 * Linear constraint whose variables are fixed; [update] pushes the current row with `chgCoeff` and `RHS`.
 */
private class InstalledLinearConstraint(
    override val slack: GRBVar?,
    override val slackWeight: Double?,
    private val compiled: CompiledLinear,
    private val variables: Map<Variable, GRBVar>,
    private val constraint: GRBConstr,
) : InstalledControlConstraint {
    override fun update(model: GRBModel, self: Device, otherDevice: Device?, settings: QpSettings, deltaTime: Double) {
        val row = compiled.evaluate(FormulaRuntime(self, otherDevice, settings, deltaTime))
        constraint.set(GRB.DoubleAttr.RHS, row.rhs)
        variables.forEach { [variable, gurobiVariable] ->
            model.chgCoeff(constraint, gurobiVariable, row.coefficientOf(variable))
        }
    }
}

/**
 * Quadratic constraint with fixed quadratic terms; [update] refreshes only its RHS.
 */
private class InstalledQuadraticConstraint(
    private val compiled: CompiledQuadratic,
    private val constraint: GRBQConstr,
) : InstalledControlConstraint {
    override val slack: GRBVar? = null

    override val slackWeight: Double? = null

    override fun update(model: GRBModel, self: Device, otherDevice: Device?, settings: QpSettings, deltaTime: Double) {
        constraint.set(GRB.DoubleAttr.QCRHS, compiled.rhs(FormulaRuntime(self, otherDevice, settings, deltaTime)))
    }
}
