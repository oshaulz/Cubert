package frc.robot.subsystems.effector

import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.math.system.plant.LinearSystemId
import edu.wpi.first.math.util.Units
import edu.wpi.first.units.Units.RotationsPerSecond
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj.simulation.DCMotorSim

/**
 * Simulation implementation of the Effector IO.
 */
class EffectorIOSim : EffectorIO {
    private val launcherMotor = DCMotor.getKrakenX60Foc(1)
    private val launcherPlant = LinearSystemId.createDCMotorSystem(launcherMotor, 0.005, 1.0)
    private val launcherSim = DCMotorSim(launcherPlant, launcherMotor, 1.0, 0.0)
    
    private val queueMotor = DCMotor.getKrakenX60Foc(1)
    private val queuePlant = LinearSystemId.createDCMotorSystem(queueMotor, 0.002, 10.0)
    private val queueSim = DCMotorSim(queuePlant, queueMotor, 10.0, 0.0)

    private var launcherAppliedVolts = 0.0
    private var queueAppliedVolts = 0.0
    
    private var launcherClosedLoop = false
    private var launcherSetpointRps = 0.0

    // Simulated sensors
    private var entryDistance = 1.0
    private var shooterDistance = 1.0
    private var entryValid = true
    private var shooterValid = true

    override fun updateInputs(inputs: EffectorIO.EffectorIOInputs) {
        if (launcherClosedLoop) {
            val currentRps = Units.radiansToRotations(launcherSim.angularVelocityRadPerSec)
            val error = launcherSetpointRps - currentRps
            launcherAppliedVolts = error * 0.1 + launcherSetpointRps * 0.05 // kP + kF
            launcherAppliedVolts = launcherAppliedVolts.coerceIn(-12.0, 12.0)
        }

        launcherSim.setInput(launcherAppliedVolts)
        launcherSim.update(0.02)
        queueSim.setInput(queueAppliedVolts)
        queueSim.update(0.02)

        inputs.launcherVelocityRps = Units.radiansToRotations(launcherSim.angularVelocityRadPerSec)
        inputs.launcherAppliedVolts = launcherAppliedVolts
        inputs.launcherCurrentAmps = launcherSim.currentDrawAmps

        inputs.queueVelocityRps = Units.radiansToRotations(queueSim.angularVelocityRadPerSec)
        inputs.queueAppliedVolts = queueAppliedVolts
        inputs.queueCurrentAmps = queueSim.currentDrawAmps
        
        inputs.entryDistanceMeters = entryDistance
        inputs.isEntryValid = entryValid
        inputs.shooterDistanceMeters = shooterDistance
        inputs.isShooterValid = shooterValid
    }

    override fun setLauncherVoltage(volts: Voltage) {
        launcherClosedLoop = false
        launcherAppliedVolts = volts.`in`(Volts)
    }

    override fun setQueueVoltage(volts: Voltage) {
        queueAppliedVolts = volts.`in`(Volts)
    }
    
    override fun setLauncherVelocity(velocity: AngularVelocity) {
        launcherClosedLoop = true
        launcherSetpointRps = velocity.`in`(RotationsPerSecond)
    }

    fun setRanges(entryMeters: Double, shooterMeters: Double, entryValid: Boolean = true, shooterValid: Boolean = true) {
        this.entryDistance = entryMeters
        this.shooterDistance = shooterMeters
        this.entryValid = entryValid
        this.shooterValid = shooterValid
    }
}
