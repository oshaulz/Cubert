package frc.robot.subsystems.intake

import edu.wpi.first.math.MathUtil
import edu.wpi.first.units.Units
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine
import org.littletonrobotics.junction.Logger

import org.littletonrobotics.junction.inputs.LoggableInputs
import org.littletonrobotics.junction.AutoLogOutput
import kotlin.math.abs

class Intake(private val io: IntakeIO) : SubsystemBase() {
    private val inputs = IntakeIOInputsAutoLogged()
    private val sysId: SysIdRoutine

    init {
        sysId = SysIdRoutine(
            SysIdRoutine.Config(
                null,
                null,
                null
            ) { state: SysIdRoutineLog.State? ->
                Logger.recordOutput("Intake/SysIdState", state.toString())
            },
            SysIdRoutine.Mechanism(
                { voltage: Voltage? -> voltage?.let { setPivotVoltage(it.`in`(Units.Volts)) } },
                { log: SysIdRoutineLog? ->
                    log?.motor("pivot")
                        ?.voltage(Units.Volts.of(inputs.pivotAppliedVolts))
                        ?.angularPosition(Units.Radians.of(inputs.pivotPositionRad))
                        ?.angularVelocity(Units.RadiansPerSecond.of(inputs.pivotVelocityRadPerSec))
                },
                this
            )
        )
    }

    override fun periodic() {
        io.updateInputs(inputs)
        (inputs as? LoggableInputs)?.let {
            Logger.processInputs("Intake", it)
        }

        if (DriverStation.isDisabled()) {
            stop()
        }
    }

    fun setPivotVoltage(volts: Double) {
        io.setPivotVoltage(MathUtil.clamp(volts, -12.0, 12.0))
    }

    fun setPivotPosition(rad: Double) {
        val clamped = MathUtil.clamp(rad, IntakeConstants.PIVOT_MIN_ANGLE_RAD, IntakeConstants.PIVOT_MAX_ANGLE_RAD)
        io.setPivotPosition(clamped)
    }

    fun setRollerVoltage(volts: Double) {
        io.setRollerVoltage(MathUtil.clamp(volts, -12.0, 12.0))
    }

    fun runRollerIntake() {
        setRollerVoltage(IntakeConstants.ROLLER_INTAKE_VOLTAGE)
    }

    fun runRollerEject() {
        setRollerVoltage(IntakeConstants.ROLLER_EJECT_VOLTAGE)
    }

    fun stopRoller() {
        setRollerVoltage(0.0)
    }

    fun deploy() {
        setPivotPosition(IntakeConstants.PIVOT_DEPLOY_RAD)
    }

    fun stow() {
        setPivotPosition(IntakeConstants.PIVOT_STOW_RAD)
    }

    fun stop() {
        stopRoller()
        setPivotVoltage(0.0)
    }

    @AutoLogOutput
    fun isDeployed(): Boolean {
        return abs(inputs.pivotPositionRad - IntakeConstants.PIVOT_DEPLOY_RAD) < IntakeConstants.PIVOT_TOLERANCE_RAD
    }

    @AutoLogOutput
    fun isStowed(): Boolean {
        return abs(inputs.pivotPositionRad - IntakeConstants.PIVOT_STOW_RAD) < IntakeConstants.PIVOT_TOLERANCE_RAD
    }

    /** Returns a command to run a quasistatic test in the specified direction.  */
    fun sysIdQuasistatic(direction: SysIdRoutine.Direction?): Command? {
        return sysId.quasistatic(direction)
    }

    /** Returns a command to run a dynamic test in the specified direction.  */
    fun sysIdDynamic(direction: SysIdRoutine.Direction?): Command? {
        return sysId.dynamic(direction)
    }
}
