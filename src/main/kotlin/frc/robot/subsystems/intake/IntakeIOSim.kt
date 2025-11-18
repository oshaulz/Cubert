package frc.robot.subsystems.intake

import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim
import edu.wpi.first.wpilibj.simulation.DCMotorSim
import frc.robot.Constants

import edu.wpi.first.math.system.plant.LinearSystemId

import frc.robot.subsystems.intake.IntakeIOInputs

class IntakeIOSim : IntakeIO {
    private val pivotSim = SingleJointedArmSim(
        IntakeConstants.PIVOT_GEARBOX,
        IntakeConstants.PIVOT_GEAR_RATIO,
        SingleJointedArmSim.estimateMOI(IntakeConstants.PIVOT_LENGTH_METERS, IntakeConstants.PIVOT_MASS_KG),
        IntakeConstants.PIVOT_LENGTH_METERS,
        IntakeConstants.PIVOT_MIN_ANGLE_RAD,
        IntakeConstants.PIVOT_MAX_ANGLE_RAD,
        true,
        IntakeConstants.PIVOT_MIN_ANGLE_RAD
    )

    private val rollerSim = DCMotorSim(
        LinearSystemId.createDCMotorSystem(
            IntakeConstants.ROLLER_GEARBOX, 
            0.001, // J kg*m^2
            IntakeConstants.ROLLER_GEAR_RATIO
        ),
        IntakeConstants.ROLLER_GEARBOX
    )

    private var pivotAppliedVolts = 0.0
    private var rollerAppliedVolts = 0.0

    override fun updateInputs(inputs: IntakeIOInputs) {
        pivotSim.update(0.02)
        rollerSim.update(0.02)

        inputs.pivotPositionRad = pivotSim.angleRads
        inputs.pivotVelocityRadPerSec = pivotSim.velocityRadPerSec
        inputs.pivotAppliedVolts = pivotAppliedVolts
        inputs.pivotCurrentAmps = pivotSim.currentDrawAmps

        inputs.rollerVelocityRadPerSec = rollerSim.angularVelocityRadPerSec
        inputs.rollerAppliedVolts = rollerAppliedVolts
        inputs.rollerCurrentAmps = rollerSim.currentDrawAmps
    }

    override fun setPivotVoltage(volts: Double) {
        pivotAppliedVolts = volts
        pivotSim.setInputVoltage(volts)
    }

    override fun setPivotPosition(rad: Double) {
        // Sim doesn't have built-in closed loop, so we simulate a simple P controller for position mode
        // or just rely on setPivotVoltage being used by the subsystem if it implements PID.
        // But the IO interface has setPivotPosition, which implies the IO layer handles the closed loop (like TalonFX).
        // So we should simulate the closed loop here.
        val error = rad - pivotSim.angleRads
        val volts = error * IntakeConstants.PIVOT_KP
        setPivotVoltage(volts)
    }

    override fun setRollerVoltage(volts: Double) {
        rollerAppliedVolts = volts
        rollerSim.setInputVoltage(volts)
    }
}
