package frc.robot.subsystems.elevator

import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj.simulation.ElevatorSim
import edu.wpi.first.math.system.plant.DCMotor

/**
 * Simulation implementation of the Elevator IO.
 */
class ElevatorIOSim : ElevatorIO {
    // Switch to Kraken X60 (2 motors)
    private val sim = ElevatorSim(
        DCMotor.getKrakenX60Foc(2),
        10.0, // Gear ratio
        5.0, // Carriage mass kg
        0.05, // Drum radius m
        0.0, // Min height
        2.0, // Max height
        true, // Simulate gravity
        0.0
    )

    private var appliedVolts = 0.0
    private var closedLoop = false
    private var setpointMeters = 0.0

    override fun updateInputs(inputs: ElevatorIO.ElevatorIOInputs) {
        if (closedLoop) {
            val error = setpointMeters - sim.positionMeters
            appliedVolts = error * 20.0 // kP tuned for meters
            // Add Gravity feedforward roughly
            appliedVolts += 0.5
            appliedVolts = appliedVolts.coerceIn(-12.0, 12.0)
        }

        sim.setInput(appliedVolts)
        sim.update(0.02)

        inputs.positionMeters = sim.positionMeters
        inputs.velocityMetersPerSec = sim.velocityMetersPerSecond
        inputs.leaderAppliedVolts = appliedVolts
        inputs.leaderCurrentAmps = sim.currentDrawAmps / 2.0
        inputs.followerAppliedVolts = appliedVolts
        inputs.followerCurrentAmps = sim.currentDrawAmps / 2.0
    }

    override fun setPosition(position: Distance) {
        closedLoop = true
        setpointMeters = position.`in`(Meters)
    }

    override fun setVoltage(volts: Voltage) {
        closedLoop = false
        appliedVolts = volts.`in`(Volts)
    }
}
