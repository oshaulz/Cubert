package frc.robot.subsystems.intake

import edu.wpi.first.math.controller.ProfiledPIDController
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.math.system.plant.LinearSystemId
import edu.wpi.first.math.trajectory.TrapezoidProfile
import edu.wpi.first.math.util.Units
import edu.wpi.first.units.Units.Rotations
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj.simulation.DCMotorSim
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim
import frc.robot.Constants

/**
 * Simulation implementation of the Intake IO.
 */
class IntakeIOSim : IntakeIO {
    private val pivotMotor = DCMotor.getKrakenX60Foc(1)
    private val pivotPlant = LinearSystemId.createSingleJointedArmSystem(
        pivotMotor,
        SingleJointedArmSim.estimateMOI(0.3, 5.0),
        Constants.Intake.PIVOT_GEAR_RATIO
    )
    private val pivotSim = SingleJointedArmSim(
        pivotPlant,
        pivotMotor,
        Constants.Intake.PIVOT_GEAR_RATIO,
        0.3, // length
        -Math.PI / 2,
        Math.PI / 2,
        true,
        0.0 // noise
    )

    private val rollerMotor = DCMotor.getKrakenX60Foc(1)
    private val rollerPlant = LinearSystemId.createDCMotorSystem(
        rollerMotor,
        0.004,
        Constants.Intake.ROLLER_GEAR_RATIO
    )
    private val rollerSim = DCMotorSim(
        rollerPlant,
        rollerMotor,
        Constants.Intake.ROLLER_GEAR_RATIO,
        0.0 // noise
    )

    private val pivotController = ProfiledPIDController(
        12.0, 0.0, 0.0,
        TrapezoidProfile.Constraints(10.0, 20.0)
    )

    private var pivotAppliedVolts = 0.0
    private var rollerAppliedVolts = 0.0
    private var pivotClosedLoop = false

    override fun updateInputs(inputs: IntakeIO.IntakeIOInputs) {
        if (pivotClosedLoop) {
            val currentRot = Units.radiansToRotations(pivotSim.angleRads)
            pivotAppliedVolts = pivotController.calculate(currentRot)
            pivotAppliedVolts = pivotAppliedVolts.coerceIn(-12.0, 12.0)
        }

        pivotSim.setInput(pivotAppliedVolts)
        pivotSim.update(0.02)
        rollerSim.setInput(rollerAppliedVolts)
        rollerSim.update(0.02)

        inputs.pivotPositionRot = Units.radiansToRotations(pivotSim.angleRads)
        inputs.pivotVelocityRps = Units.radiansToRotations(pivotSim.velocityRadPerSec)
        inputs.pivotAppliedVolts = pivotAppliedVolts
        inputs.pivotCurrentAmps = pivotSim.currentDrawAmps

        inputs.rollerVelocityRps = Units.radiansToRotations(rollerSim.angularVelocityRadPerSec)
        inputs.rollerAppliedVolts = rollerAppliedVolts
        inputs.rollerCurrentAmps = rollerSim.currentDrawAmps
    }

    override fun setPivotVoltage(volts: Voltage) {
        pivotClosedLoop = false
        pivotAppliedVolts = volts.`in`(Volts)
    }

    override fun setRollerVoltage(volts: Voltage) {
        rollerAppliedVolts = volts.`in`(Volts)
    }

    override fun setPivotPosition(position: Angle) {
        if (!pivotClosedLoop) {
            pivotController.reset(Units.radiansToRotations(pivotSim.angleRads))
            pivotClosedLoop = true
        }
        pivotController.goal = TrapezoidProfile.State(position.`in`(Rotations), 0.0)
    }
}
