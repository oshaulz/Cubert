package frc.robot.subsystems.superstructure

import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.SubsystemBase
import frc.robot.subsystems.collector.Collector
import frc.robot.subsystems.intake.Intake
import frc.robot.subsystems.shooter.Shooter
import org.littletonrobotics.junction.AutoLog
import org.littletonrobotics.junction.Logger

class Superstructure(
    private val intake: Intake,
    private val collector: Collector,
    private val shooter: Shooter
) : SubsystemBase() {

    enum class Goal {
        IDLE,
        INTAKE,
        SHOOT,
        EJECT
    }

    @AutoLog
    open class SuperstructureState {
        @JvmField var goal: Goal = Goal.IDLE
        @JvmField var hasGamePiece: Boolean = false
        @JvmField var shooterReady: Boolean = false
    }

    private val state = SuperstructureStateAutoLogged()
    private var currentGoal = Goal.IDLE

    override fun periodic() {
        state.goal = currentGoal
        state.hasGamePiece = collector.hasGamePiece()
        state.shooterReady = shooter.atSpeed()

        Logger.processInputs("Superstructure", state)

        when (currentGoal) {
            Goal.IDLE -> {
                intake.stop()
                collector.stop()
                shooter.stop()
            }
            Goal.INTAKE -> {
                intake.deploy()
                intake.runRollerIntake()
                
                // Run collector until we have a game piece
                if (!collector.hasGamePiece()) {
                    collector.collect()
                } else {
                    collector.stop()
                    // Optionally retract intake here if we want auto-stow
                    intake.stow()
                }
            }
            Goal.SHOOT -> {
                intake.stow()
                intake.stopRoller()
                
                shooter.shoot()

                if (shooter.atSpeed() && collector.hasGamePiece()) {
                    collector.collect() // Feed into shooter
                } else {
                    collector.stop()
                }
            }
            Goal.EJECT -> {
                intake.deploy()
                intake.runRollerEject()
                collector.eject()
                shooter.stop() // Or reverse if needed
            }
        }
    }

    fun setGoal(goal: Goal) {
        this.currentGoal = goal
    }

    fun runGoalCommand(goal: Goal): Command {
        return Commands.startEnd(
            { setGoal(goal) },
            { setGoal(Goal.IDLE) },
            this
        )
    }
    
    fun intakeCommand(): Command = runGoalCommand(Goal.INTAKE)
    fun shootCommand(): Command = runGoalCommand(Goal.SHOOT)
    fun ejectCommand(): Command = runGoalCommand(Goal.EJECT)
}

