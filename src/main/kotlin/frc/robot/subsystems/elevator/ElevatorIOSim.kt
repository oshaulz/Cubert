package frc.robot.subsystems.elevator

import edu.wpi.first.math.controller.ProfiledPIDController
import edu.wpi.first.math.trajectory.TrapezoidProfile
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

    private val controller = ProfiledPIDController(
        20.0, 0.0, 0.0,
        TrapezoidProfile.Constraints(2.0, 5.0)
    )

    private var appliedVolts = 0.0
    private var closedLoop = false
    
    override fun updateInputs(inputs: ElevatorIO.ElevatorIOInputs) {
        if (closedLoop) {
            appliedVolts = controller.calculate(sim.positionMeters)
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
        if (!closedLoop) {
            controller.reset(sim.positionMeters)
            closedLoop = true
        }
        controller.goal = TrapezoidProfile.State(position.`in`(Meters), 0.0)
    }

    override fun setVoltage(volts: Voltage) {
        closedLoop = false
        appliedVolts = volts.`in`(Volts)
    }
}
