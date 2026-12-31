package it.unibo.collektive.solver.projections

import it.unibo.collektive.admm.DualParams
import it.unibo.collektive.admm.LocalDualUpdate
import it.unibo.collektive.admm.SuggestedControl
import it.unibo.collektive.control.cbf.CBF
import it.unibo.collektive.control.clf.CLF
import it.unibo.collektive.model.Device
import it.unibo.collektive.model.SpeedControl2D
import it.unibo.collektive.solver.QpSettings
import it.unibo.collektive.solver.Solver

class ProjectionSolver(
    override val settings: QpSettings,
    override val isLocalModelAvailable: Boolean,
    override val isPairwiseModelAvailable: Boolean
) : Solver {
    override fun setupLocalModel(
        device: Device,
        localCLFs: List<CLF>,
        localCBFs: List<CBF>
    ) {
        TODO("Not yet implemented")
    }

    override fun setupPairwiseModel(
        device: Device,
        otherDevice: Device,
        pairwiseCBFs: List<CBF>
    ) {
        TODO("Not yet implemented")
    }

    override fun <ID : Comparable<ID>> updateAndSolveLocal(
        device: Device,
        uNominal: DoubleArray,
        duals: Map<ID, DualParams>,
        deltaTime: Double
    ): SpeedControl2D {
        TODO("Not yet implemented")
    }

    override fun updateAndSolvePairwise(
        device: Device,
        otherDevice: Device,
        duals: LocalDualUpdate,
        deltaTime: Double
    ): SuggestedControl {
        TODO("Not yet implemented")
    }
}
