package it.unibo.collektive.alchemist

import it.unibo.alchemist.boundary.kotlindsl.DeploymentsContext
import it.unibo.alchemist.boundary.kotlindsl.SimulationContext
import it.unibo.alchemist.boundary.launchers.DefaultLauncher
import it.unibo.alchemist.boundary.swingui.monitor.impl.SwingGUI
import it.unibo.alchemist.model.Environment
import it.unibo.alchemist.model.Incarnation
import it.unibo.alchemist.model.Node
import it.unibo.alchemist.model.NodeReaction
import it.unibo.alchemist.model.actions.SpeedToTarget
import it.unibo.alchemist.model.deployments.Point
import it.unibo.alchemist.model.implementations.reactions.MoveTarget
import it.unibo.alchemist.model.molecules.SimpleMolecule
import it.unibo.alchemist.model.positions.Euclidean2DPosition
import it.unibo.alchemist.model.terminators.AfterTime
import it.unibo.alchemist.model.times.DoubleTime
import it.unibo.collektive.admm.Tolerance
import it.unibo.collektive.alchemist.device.SimulationQpSettings
import it.unibo.collektive.alchemist.device.sensors.impl.LocationSensorProperty
import it.unibo.collektive.alchemist.device.sensors.impl.SolverProperty
import it.unibo.collektive.alchemist.device.sensors.impl.TimeSensorProperty
import it.unibo.collektive.solver.QpSettings
import org.apache.commons.math3.random.RandomGenerator

/*
 * Building blocks shared by the `*.alchemist.kts` scenarios in `simulation/src/main/kts`.
 */

private const val ADMM_TOLERANCE = 1e-2

/**
 * QP settings used by every robot unless a scenario overrides them.
 */
val defaultQpSettings: QpSettings =
    SimulationQpSettings("qp", false, 10.0, 0.5, 2.0, Tolerance(ADMM_TOLERANCE, ADMM_TOLERANCE))

/**
 * Deploys a robot at ([x], [y]) running the Collektive [entrypoint] (`<JvmClass>.<function>`) at [frequency] Hz,
 * followed by [SpeedToTarget] to apply the computed velocity, and chasing the target with id [targetId].
 * [communicationDistance] is deployed only when not null.
 */
@Suppress("LongParameterList")
context(
    _: Incarnation<Any?, Euclidean2DPosition>,
    _: RandomGenerator,
    environment: Environment<Any?, Euclidean2DPosition>
)
fun DeploymentsContext<Any?, Euclidean2DPosition>.robot(
    x: Double,
    y: Double,
    entrypoint: String,
    targetId: Int,
    maxSpeed: Double = 2.0,
    communicationDistance: Double? = null,
    safeMargin: Double = 1.0,
    frequency: Double = 100.0,
    controlPeriodMS: Double = 100.0,
    qpSettings: QpSettings = defaultQpSettings,
) = deploy(Point(environment, x, y)) {
    val node = contextOf<Node<Any?>>()
    node.setAll(
        "Robot" to true,
        "MaxSpeed" to maxSpeed,
        "SafeMargin" to safeMargin,
        "TargetID" to targetId,
        "CommunicationDistance" to communicationDistance,
        "TimeDistribution" to frequency,
        "ControlPeriodMS" to controlPeriodMS,
    )
    capability(LocationSensorProperty(environment, node))
    capability(TimeSensorProperty(environment, node))
    capability(SolverProperty(environment, node, qpSettings))
    program(entrypoint, frequency) {
        action(SpeedToTarget<Any?, Euclidean2DPosition>(environment, contextOf<NodeReaction<Any?>>()))
    }
}

/**
 * Deploys the target with id [id] at ([x], [y]).
 */
context(
    _: Incarnation<Any?, Euclidean2DPosition>,
    _: RandomGenerator,
    environment: Environment<Any?, Euclidean2DPosition>
)
fun DeploymentsContext<Any?, Euclidean2DPosition>.target(x: Double, y: Double, id: Int) =
    deploy(Point(environment, x, y)) { contextOf<Node<Any?>>().setAll("Target" to id) }

/**
 * Deploys a static obstacle centred in ([x], [y]) with safety [radius] and extra [margin].
 */
context(
    _: Incarnation<Any?, Euclidean2DPosition>,
    _: RandomGenerator,
    environment: Environment<Any?, Euclidean2DPosition>
)
fun DeploymentsContext<Any?, Euclidean2DPosition>.obstacle(
    x: Double,
    y: Double,
    radius: Double = 3.0,
    margin: Double = 2.0,
) = deploy(Point(environment, x, y)) {
    contextOf<Node<Any?>>().setAll("Obstacle" to true, "SafeRadius" to radius, "SafeMargin" to margin)
}

/**
 * Moves the target with id [targetId] to ([x], [y]) at simulated time [atTime].
 */
context(environment: Environment<Any?, Euclidean2DPosition>)
fun moveTargetReaction(atTime: Double, x: Double, y: Double, targetId: Int = 1) =
    environment.addReaction(MoveTarget(environment, DoubleTime(atTime), x, y, targetId))

/**
 * Applies the run options Gradle passes as system properties:
 * `carol.effects` opens a paused Swing GUI with that effects file, `carol.endTime` stops the run at that time.
 */
fun SimulationContext<Any?, Euclidean2DPosition>.configureRun(environment: Environment<Any?, Euclidean2DPosition>) {
    System.getProperty("carol.effects")?.let { effects ->
        monitor(SwingGUI(environment, effects))
        launcher(DefaultLauncher(emptyList(), false))
    }
    System.getProperty("carol.endTime")?.let { environment.addTerminator(AfterTime(DoubleTime(it.toDouble()))) }
}

private fun Node<Any?>.setAll(vararg molecules: Pair<String, Any?>) = molecules
    .filter { (_, value) -> value != null }
    .forEach { (name, value) -> this[SimpleMolecule(name)] = value }
