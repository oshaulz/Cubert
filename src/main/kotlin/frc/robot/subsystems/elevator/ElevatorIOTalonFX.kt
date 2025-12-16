package frc.robot.subsystems.elevator

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.Follower
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.math.util.Units
import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.Voltage
import frc.robot.Constants

/**
 * TalonFX implementation of the Elevator IO.
 */
class ElevatorIOTalonFX : ElevatorIO {
    private val leader = TalonFX(Constants.Elevator.LEADER_ID)
    private val follower = TalonFX(Constants.Elevator.FOLLOWER_ID)

    private val voltageControl = VoltageOut(0.0)
    private val positionControl = MotionMagicVoltage(0.0)

    private val position = leader.position
    private val velocity = leader.velocity
    private val leaderAppliedVolts = leader.motorVoltage
    private val leaderCurrent = leader.supplyCurrent
    private val leaderTemp = leader.deviceTemp

    private val followerAppliedVolts = follower.motorVoltage
    private val followerCurrent = follower.supplyCurrent
    private val followerTemp = follower.deviceTemp

    // Placeholder conversions
    private val GEAR_RATIO = 10.0
    private val DRUM_RADIUS_METERS = Units.inchesToMeters(1.5)

    init {
        val leaderConfig = TalonFXConfiguration()
        leaderConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive
        leaderConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake
        leaderConfig.Slot0.kP = 20.0 // Placeholder
        leaderConfig.Slot0.kI = 0.0
        leaderConfig.Slot0.kD = 0.0
        leaderConfig.Slot0.kV = 0.0
        leaderConfig.Slot0.kS = 0.0
        leaderConfig.Slot0.kG = 0.0
        leaderConfig.Slot0.kA = 0.0
        leaderConfig.MotionMagic.MotionMagicCruiseVelocity = 50.0 // RPS
        leaderConfig.MotionMagic.MotionMagicAcceleration = 100.0 // RPS/s
        leaderConfig.MotionMagic.MotionMagicExpo_kV = 0.12 // Placeholder
        leaderConfig.MotionMagic.MotionMagicExpo_kA = 0.1 // Placeholder
        
        leader.configurator.apply(leaderConfig)

        val followerConfig = TalonFXConfiguration()
        followerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake
        follower.configurator.apply(followerConfig)
        
        follower.setControl(Follower(Constants.Elevator.LEADER_ID, false))

        BaseStatusSignal.setUpdateFrequencyForAll(
            50.0,
            position, velocity, leaderAppliedVolts, leaderCurrent, leaderTemp,
            followerAppliedVolts, followerCurrent, followerTemp
        )
        leader.optimizeBusUtilization()
        follower.optimizeBusUtilization()
    }

    override fun updateInputs(inputs: ElevatorIO.ElevatorIOInputs) {
        BaseStatusSignal.refreshAll(
            position, velocity, leaderAppliedVolts, leaderCurrent, leaderTemp,
            followerAppliedVolts, followerCurrent, followerTemp
        )

        // Convert rotations to meters
        val rotations = position.valueAsDouble
        val meters = rotationsToMeters(rotations)
        
        inputs.positionMeters = meters
        inputs.velocityMetersPerSec = rotationsToMeters(velocity.valueAsDouble)
        
        inputs.leaderAppliedVolts = leaderAppliedVolts.valueAsDouble
        inputs.leaderCurrentAmps = leaderCurrent.valueAsDouble
        inputs.leaderTempCelcius = leaderTemp.valueAsDouble
        
        inputs.followerAppliedVolts = followerAppliedVolts.valueAsDouble
        inputs.followerCurrentAmps = followerCurrent.valueAsDouble
        inputs.followerTempCelcius = followerTemp.valueAsDouble
    }

    override fun setPosition(position: Distance) {
        val rotations = metersToRotations(position.`in`(Meters))
        leader.setControl(positionControl.withPosition(rotations))
    }

    override fun setVoltage(volts: Voltage) {
        leader.setControl(voltageControl.withOutput(volts.`in`(Volts)))
    }
    
    private fun rotationsToMeters(rotations: Double): Double {
        return (rotations / GEAR_RATIO) * (2 * Math.PI * DRUM_RADIUS_METERS)
    }
    
    private fun metersToRotations(meters: Double): Double {
        return (meters / (2 * Math.PI * DRUM_RADIUS_METERS)) * GEAR_RATIO
    }
}
