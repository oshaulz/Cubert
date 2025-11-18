package frc.robot.subsystems.collector

import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.wpilibj.simulation.DCMotorSim
import frc.robot.Constants

import edu.wpi.first.math.system.plant.LinearSystemId

import frc.robot.subsystems.collector.CollectorIOInputs

class CollectorIOSim : CollectorIO {
    private val sim = DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            CollectorConstants.GEARBOX, 
            0.001, // J kg*m^2
            CollectorConstants.GEAR_RATIO
        ),
        CollectorConstants.GEARBOX
    )
    private var appliedVolts = 0.0

    override fun updateInputs(inputs: CollectorIOInputs) {
        sim.update(0.02)
        inputs.velocityRadPerSec = sim.angularVelocityRadPerSec
        inputs.appliedVolts = appliedVolts
        inputs.currentAmps = sim.currentDrawAmps
        inputs.objectDetected = false // Sim: user can toggle this in GUI if we expose it, or just false
    }

    override fun setVoltage(volts: Double) {
        appliedVolts = volts
        sim.setInputVoltage(volts)
    }
}
