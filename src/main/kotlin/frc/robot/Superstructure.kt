package frc.robot

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap
import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.Units.RotationsPerSecond
import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.wpilibj2.command.button.Trigger
import frc.robot.subsystems.effector.Effector
import frc.robot.subsystems.effector.EffectorCommands
import frc.robot.subsystems.elevator.Elevator
import frc.robot.subsystems.elevator.ElevatorCommands
import frc.robot.subsystems.intake.Intake
import frc.robot.subsystems.intake.IntakeCommands
import frc.robot.subsystems.singulator.Singulator
import frc.robot.subsystems.singulator.SingulatorCommands
import frc.robot.util.LoggedTunableNumber
import org.littletonrobotics.junction.Logger

/**
 * The Superstructure acts as a coordinator for the robot's subsystems (Intake, Singulator, Elevator, Effector).
 * It manages high-level state (Goals) and orchestrates complex interactions like handoffs and shooting sequences.
 * 
 * Instead of subsystems talking to each other directly, the Superstructure reads their state and issues commands.
 */
class Superstructure(
    private val intake: Intake,
    private val singulator: Singulator,
    private val elevator: Elevator,
    private val effector: Effector
) : SubsystemBase() {

    // =========================================================================================
    // SHOOTING CONFIGURATION
    // =========================================================================================

    /**
     * Represents the target state for the shooting mechanism.
     * @param height The elevator height.
     * @param velocity The effector launch velocity.
     */
    data class ShootingState(val height: Distance, val velocity: AngularVelocity)

    // Interpolating maps to calculate shooting parameters based on distance from target
    private val heightMap = InterpolatingDoubleTreeMap()
    private val velocityMap = InterpolatingDoubleTreeMap()
    
    // Tunable numbers for Development Mode, allowing real-time adjustment without redeploying
    private val devHeight = LoggedTunableNumber("Superstructure/DevHeight", Elevator.LEVEL_3.`in`(Meters))
    private val devVelocity = LoggedTunableNumber("Superstructure/DevVelocity", 60.0)

    init {
        // Populate maps (Distance Meters -> Value)
        // These values should be tuned on the real field
        heightMap.put(2.0, Elevator.LEVEL_2.`in`(Meters))
        heightMap.put(5.0, Elevator.LEVEL_3.`in`(Meters))
        heightMap.put(8.0, Elevator.LEVEL_4.`in`(Meters))

        velocityMap.put(2.0, 50.0)
        velocityMap.put(5.0, 60.0)
        velocityMap.put(8.0, 80.0)
    }

    /**
     * Calculates the target shooting state based on distance.
     * Use [Constants.TUNING_MODE] to switch between mapped values and dev tunables.
     */
    fun getShootingState(distance: Distance): ShootingState {
        val distanceMeters = distance.`in`(Meters)
        val state = if (Constants.TUNING_MODE) {
            ShootingState(
                Meters.of(devHeight.get()),
                RotationsPerSecond.of(devVelocity.get())
            )
        } else {
            ShootingState(
                Meters.of(heightMap.get(distanceMeters)),
                RotationsPerSecond.of(velocityMap.get(distanceMeters))
            )
        }
        Logger.recordOutput("Superstructure/Shooting/Distance", distanceMeters)
        Logger.recordOutput("Superstructure/Shooting/TargetHeight", state.height.`in`(Meters))
        Logger.recordOutput("Superstructure/Shooting/TargetVelocity", state.velocity.`in`(RotationsPerSecond))
        return state
    }


    // =========================================================================================
    // STATE MANAGEMENT
    // =========================================================================================

    /**
     * Enum defining the high-level goals of the Superstructure.
     * This helps track what the robot "thinks" it is doing.
     */
    enum class Goal {
        IDLE,
        INTAKE,
        SCORE_L1,
        SCORE_L2,
        SCORE_L3,
        SCORE_L4,
        SHOOT,
        PLACE,
        EJECT
    }

    private var currentGoal = Goal.IDLE
    
    // Tracks if a game piece is currently being transferred between Singulator and Effector
    // Used to handle the brief moment where the piece is in the "gap" between sensors.
    private var isTransferring = false
    
    init {
        // Automatic Handoff Trigger
        // If the Singulator has a piece, the Effector is empty, and we are at the bottom (handoff position),
        // automatically trigger a transfer.
        // Condition: Only active when IDLE to prevent interfering with active Intake commands.
        Trigger {
            singulator.hasCube() && 
            !effector.isFull() && 
            elevator.atBottom() && 
            !isTransferring && 
            currentGoal == Goal.IDLE
        }.onTrue(retrieveGamePieceCommand())
    }
    
    override fun periodic() {
        // Log internal state for debugging
        Logger.recordOutput("Superstructure/Goal", currentGoal.name)
        Logger.recordOutput("Superstructure/Transferring", isTransferring)
        
        // Update Transferring State logic
        // If we were transferring, check if the piece has arrived at the Effector entry sensor.
        if (isTransferring) {
            if (effector.hasGamePieceEntry()) {
                // Arrived!
                isTransferring = false
            }
        }
    }
    
    // =========================================================================================
    // COMMAND FACTORIES
    // =========================================================================================
    
    /**
     * Command to run the Intake and Singulator sequence.
     * Handles:
     * 1. Deploying and running intake rollers.
     * 2. Feeding the Singulator.
     * 3. Managing "Pass-Through" logic: if the Effector is empty, feed straight through.
     * 4. "Holding" logic: if the system is full, stop rollers to prevent jamming.
     */
    fun intakeCommand(): Command {
        return Commands.runOnce(Runnable { currentGoal = Goal.INTAKE })
            .andThen(
                Commands.run(Runnable {
                    // Intake Logic: Controls Intake + Singulator
                    // Acts as a "Pass Through" if Effector needs a piece.
                    
                    if (singulator.hasCube() && effector.isFull()) {
                        // Full -> Hold
                        // Both Singulator and Effector have pieces. Stop intake to prevent overfilling.
                        singulator.setRollerVoltage(Volts.of(0.0))
                        intake.setRollerVoltage(Volts.of(0.0)) 
                    } else {
                        // Empty OR Pass-Through
                        
                        // If Effector is empty, we boost singulator to FEED speed to handoff quickly.
                        if (effector.isFull()) {
                             singulator.setRollerVoltage(Singulator.INTAKE_VOLTAGE)
                        } else {
                             // Only feed if elevator is ready to receive (at bottom)
                             if (elevator.atBottom()) {
                                 singulator.setRollerVoltage(Singulator.FEED_VOLTAGE)
                             } else {
                                 // Elevator is up (e.g. Shooting L3), so just hold/intake into Singulator
                                 // If we already have a cube, STOP to avoid ejecting it into the void.
                                 if (singulator.hasCube()) {
                                     singulator.setRollerVoltage(Volts.of(0.0))
                                 } else {
                                     singulator.setRollerVoltage(Singulator.INTAKE_VOLTAGE)
                                 }
                             }
                        }
                        
                        // Always run intake to fill/refill
                        intake.setPivotPosition(Intake.DEPLOY_POSITION)
                        intake.setRollerVoltage(Intake.INTAKE_VOLTAGE)
                    }
                    
                }, intake, singulator) // NO Effector requirement -> Allows ShootCmd to run in parallel
            )
            .finallyDo(Runnable { 
                currentGoal = Goal.IDLE 
                // Stop and Stow everything when command ends/cancels
                intake.setRollerVoltage(Volts.of(0.0))
                intake.setPivotPosition(Intake.STOW_POSITION)
                singulator.setRollerVoltage(Volts.of(0.0))
            })
    }
    
    /**
     * Immediately stops the intake and stows it. 
     * Resets all voltages to 0 and goal to IDLE.
     */
    fun stopIntakeCommand(): Command {
        return Commands.runOnce({ currentGoal = Goal.IDLE })
            .andThen(Commands.runOnce({
                intake.setPivotPosition(Intake.STOW_POSITION)
                intake.setRollerVoltage(Volts.of(0.0))
                singulator.setRollerVoltage(Volts.of(0.0))
                effector.setQueueVoltage(Volts.of(0.0))
            }, intake, singulator, effector))
    }
    
    // Wrapper commands for scoring at specific levels
    fun scoreL1Command(): Command = setGoalCommand(Goal.SCORE_L1)
    fun scoreL2Command(): Command = setGoalCommand(Goal.SCORE_L2)
    fun scoreL3Command(): Command = setGoalCommand(Goal.SCORE_L3)
    fun scoreL4Command(): Command = setGoalCommand(Goal.SCORE_L4)
    
    /**
     * Orchestrates the shooting sequence.
     * 1. Checks where the game piece is (Effector vs Singulator).
     * 2. Retrieves it if necessary.
     * 3. Spools up Elevator and Effector to target.
     * 4. Feeds the piece when ready.
     * 5. Resets to Level 1 after shooting.
     *
     * @param heightSupplier Supplier for target height.
     * @param velocitySupplier Supplier for target velocity.
     * @param readyToShootSupplier External condition for firing (e.g. "is aligned").
     */
    fun shootCommand(
        heightSupplier: () -> Distance,
        velocitySupplier: () -> AngularVelocity = { Effector.SHOOT_VELOCITY },
        readyToShootSupplier: () -> Boolean = { true }
    ): Command {
        return Commands.sequence(
            shootWhileHasPiecesCommand(heightSupplier, velocitySupplier, readyToShootSupplier),
            ElevatorCommands.goToLevel1(elevator)
        )
    }

    /**
     * Recursive/Deferring command that continues to shoot as long as we have pieces.
     * Handles:
     * - Case 1: Piece in Effector -> Shoot immediately.
     * - Case 2: Piece in Singulator -> Retrieve then Shoot.
     */
    private fun shootWhileHasPiecesCommand(
        heightSupplier: () -> Distance,
        velocitySupplier: () -> AngularVelocity,
        readyToShootSupplier: () -> Boolean
    ): Command {
        return Commands.defer({
             if (effector.hasCube()) {
                 // Case 1: Shoot existing
                 prepAndShootCommand(heightSupplier, velocitySupplier, readyToShootSupplier)
                    .andThen(shootWhileHasPiecesCommand(heightSupplier, velocitySupplier, readyToShootSupplier))
             } else if (singulator.hasCube()) {
                 // Case 2: Retrieve from Singulator
                 // Standard Retrieve (always go down, retrieve, then go up to shoot)
                 retrieveAndShootCommand(heightSupplier, velocitySupplier, readyToShootSupplier)
                    .andThen(shootWhileHasPiecesCommand(heightSupplier, velocitySupplier, readyToShootSupplier))
             } else {
                 Commands.none()
             }
        }, setOf(elevator, singulator, effector))
    }
    
    /**
     * Helper sequence: Go to bottom -> Retrieve piece -> Go up and shoot.
     */
    private fun retrieveAndShootCommand(
        heightSupplier: () -> Distance,
        velocitySupplier: () -> AngularVelocity,
        readyToShootSupplier: () -> Boolean
    ): Command {
         return Commands.sequence(
             Commands.runOnce({ currentGoal = Goal.SHOOT }),
             // 1. Go to Bottom (if not there)
             Commands.either(
                 ElevatorCommands.goToLevel1(elevator).until { elevator.atBottom() },
                 Commands.none(),
                 { !elevator.atBottom() }
             ),
             // 2. Retrieve
             retrieveGamePieceCommand(),
             // 3. Prep and Fire
             prepAndShootCommand(heightSupplier, velocitySupplier, readyToShootSupplier)
         )
    }

    /**
     * Spools up the flywheel and elevator, waits for readiness, then feeds the piece.
     */
    private fun prepAndShootCommand(
        heightSupplier: () -> Distance,
        velocitySupplier: () -> AngularVelocity,
        readyToShootSupplier: () -> Boolean
    ): Command {
        return Commands.sequence(
            Commands.runOnce({ currentGoal = Goal.SHOOT }),
            // Run Elevator and Effector Spool up until ready
            Commands.run({
                val h = heightSupplier()
                val v = velocitySupplier()
                elevator.setPosition(h)
                effector.setLauncherVelocity(v)
            }, elevator, effector)
            .until {
                val h = heightSupplier()
                val v = velocitySupplier()
                val elevatorReady = elevator.isAtSetpoint(h)
                val effectorReady = effector.isAtVelocity(v)
                val otherReady = readyToShootSupplier()

                Logger.recordOutput("Superstructure/Shooting/ElevatorReady", elevatorReady)
                Logger.recordOutput("Superstructure/Shooting/EffectorReady", effectorReady)
                Logger.recordOutput("Superstructure/Shooting/OtherReady", otherReady)

                elevatorReady && effectorReady && otherReady
            },
            // Feed to Shoot
            EffectorCommands.feed(effector)
                .until { !effector.hasCube() }
                .withTimeout(1.0)
        )
    }
    
    /**
     * Command to place a game piece (scoring L1-L4 or placing in goal).
     * Handles:
     * - Immediate placement if piece is in Effector.
     * - Cooperative Handoff: If intaking, handoff while intaking.
     * - Standard Handoff: Retrieve from Singulator if needed.
     */
    fun placeCommand(): Command {
        return Commands.either(
            // Case 1: Effector has piece -> Just place
            EffectorCommands.place(effector),
            
            // Case 2: Effector is empty -> Retrieve sequence
            Commands.defer({
                val isIntaking = (currentGoal == Goal.INTAKE)
                
                if (singulator.hasCube()) {
                    if (isIntaking && elevator.atBottom()) {
                        // Cooperative Handoff
                         Commands.sequence(
                            Commands.runOnce({ currentGoal = Goal.PLACE }),
                             Commands.run({ effector.setQueueVoltage(Effector.QUEUE_VOLTAGE) }, effector)
                                .until { effector.hasGamePieceEntry() },
                             EffectorCommands.place(effector)
                        )
                    } else {
                        // Standard Handoff
                        val previousGoal = currentGoal
                        Commands.sequence(
                            Commands.runOnce({ currentGoal = Goal.PLACE }),
                            if (!elevator.atBottom()) {
                                ElevatorCommands.goToLevel1(elevator).until { elevator.atBottom() }
                            } else Commands.none(),
                            retrieveGamePieceCommand(),
                            restoreElevatorHeightCommand(previousGoal),
                            EffectorCommands.place(effector)
                        )
                    }
                } else {
                     Commands.runOnce({ currentGoal = Goal.PLACE })
                        .andThen(EffectorCommands.place(effector))
                }
            }, setOf()), // EMPTY requirements set for Defer to allow dynamic inner requirements
            
            { effector.hasCube() }
        )
    }
    
    /**
     * Internal command to transfer a piece from Singulator to Effector.
     * Runs intake/singulator/effector in sync to handoff.
     */
    private fun retrieveGamePieceCommand(): Command {
        // Only run if Singulator has piece
        return Commands.defer({
            if (singulator.hasCube() && elevator.atBottom()) {
                // 1. Parallel Race: Transfer to Effector AND Feed from Intake
                Commands.run(Runnable {
                    singulator.setRollerVoltage(Singulator.FEED_VOLTAGE)
                    effector.setQueueVoltage(Effector.QUEUE_VOLTAGE)
                    isTransferring = true
                    intake.setRollerVoltage(Intake.INTAKE_VOLTAGE) 
                }, singulator, effector, intake)
                .until { effector.hasGamePieceEntry() }
                
                // 2. Post-Transfer Settlement
                .andThen(
                    Commands.run(Runnable {
                        effector.setQueueVoltage(Volts.of(0.0))
                        singulator.setRollerVoltage(Singulator.INTAKE_VOLTAGE)
                        intake.setRollerVoltage(Intake.INTAKE_VOLTAGE)
                        isTransferring = true
                    }, singulator, effector, intake)
                    .withTimeout(0.5)
                    .until { singulator.hasCube() } 
                )
                
                .finallyDo(Runnable {
                    singulator.setRollerVoltage(Volts.of(0.0))
                    effector.setQueueVoltage(Volts.of(0.0))
                    intake.setRollerVoltage(Volts.of(0.0))
                    isTransferring = false
                })
            } else {
                Commands.none()
            }
        }, setOf(singulator, effector, intake))
    }
    
    /**
     * Sets the Superstructure goal and moves the elevator to the corresponding height.
     */
    private fun setGoalCommand(goal: Goal): Command {
        return Commands.defer({
            // Handoff Safety Interlock: Wait for any active transfers to finish
            Commands.waitUntil { !isTransferring }
                .andThen(Commands.runOnce(Runnable { currentGoal = goal }))
                .andThen(
                    when (goal) {
                        Goal.SCORE_L1 -> ElevatorCommands.goToLevel1(elevator)
                        Goal.SCORE_L2 -> ElevatorCommands.goToLevel2(elevator)
                        Goal.SCORE_L3 -> ElevatorCommands.goToLevel3(elevator)
                        Goal.SCORE_L4 -> ElevatorCommands.goToLevel4(elevator)
                        else -> Commands.none()
                    }
                )
        }, setOf(elevator))
    }

    /**
     * Helper to return the elevator to the height corresponding to a Goal.
     */
    private fun restoreElevatorHeightCommand(goal: Goal): Command {
        return when (goal) {
            Goal.SCORE_L1 -> ElevatorCommands.goToLevel1(elevator).until { elevator.isAtSetpoint(Elevator.LEVEL_1) }
            Goal.SCORE_L2 -> ElevatorCommands.goToLevel2(elevator).until { elevator.isAtSetpoint(Elevator.LEVEL_2) }
            Goal.SCORE_L3 -> ElevatorCommands.goToLevel3(elevator).until { elevator.isAtSetpoint(Elevator.LEVEL_3) }
            Goal.SCORE_L4 -> ElevatorCommands.goToLevel4(elevator).until { elevator.isAtSetpoint(Elevator.LEVEL_4) }
            else -> Commands.none()
        }
    }
}
