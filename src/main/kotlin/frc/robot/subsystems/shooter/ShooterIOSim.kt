package frc.robot.subsystems.shooter

import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.wpilibj.simulation.DCMotorSim
import frc.robot.Constants

import edu.wpi.first.math.system.plant.LinearSystemId

import frc.robot.subsystems.shooter.ShooterIOInputs

class ShooterIOSim : ShooterIO {
    private val sim = DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            ShooterConstants.GEARBOX, 
            0.001, // J kg*m^2
            ShooterConstants.GEAR_RATIO
        ),
        ShooterConstants.GEARBOX
    )
    private var appliedVolts = 0.0

    override fun updateInputs(inputs: ShooterIOInputs) {
        sim.update(0.02)
        inputs.velocityRadPerSec = sim.angularVelocityRadPerSec
        inputs.appliedVolts = appliedVolts
        inputs.currentAmps = sim.currentDrawAmps
    }

    override fun setVoltage(volts: Double) {
        appliedVolts = volts
        sim.setInputVoltage(volts)
    }

    override fun setVelocity(radPerSec: Double) {
        // Simple P controller for sim
        val error = radPerSec - sim.angularVelocityRadPerSec
        val volts = error * ShooterConstants.KP + radPerSec * ShooterConstants.KV // Feedforward
        setVoltage(volts)
    }
}
