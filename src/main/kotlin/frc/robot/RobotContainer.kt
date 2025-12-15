package frc.robot

import com.pathplanner.lib.auto.AutoBuilder
import com.pathplanner.lib.auto.NamedCommands
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.Units.RotationsPerSecond
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.button.CommandXboxController
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine
import frc.robot.commands.*
import frc.robot.generated.TunerConstants
import frc.robot.subsystems.drive.*
import frc.robot.subsystems.effector.*
import frc.robot.subsystems.elevator.*
import frc.robot.subsystems.intake.*
import frc.robot.subsystems.singulator.*
import frc.robot.subsystems.vision.*
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the [Robot]
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
class RobotContainer {
    // Subsystems
    private val drive: Drive
    private val vision: Vision
    private val intake: Intake
    private val singulator: Singulator
    private val elevator: Elevator
    private val effector: Effector
    
    private val superstructure: Superstructure

    // Controller
    private val controller = CommandXboxController(0)

    // Dashboard inputs
    private val autoChooser: LoggedDashboardChooser<Command?>

    // Simulation
    private var gamePieceSim: frc.robot.sim.GamePieceSim? = null

    /** The container for the robot. Contains subsystems, OI devices, and commands.  */
    init {
        when (Constants.currentMode) {
            Constants.Mode.REAL -> {
                // Real robot, instantiate hardware IO implementations
                val fl = TunerConstants.FrontLeft ?: throw IllegalStateException("Front left constants are null")
                val fr = TunerConstants.FrontRight ?: throw IllegalStateException("Front right constants are null")
                val bl = TunerConstants.BackLeft ?: throw IllegalStateException("Back left constants are null")
                val br = TunerConstants.BackRight ?: throw IllegalStateException("Back right constants are null")
                
                drive = Drive(
                    GyroIOPigeon2(),
                    ModuleIOTalonFX(fl),
                    ModuleIOTalonFX(fr),
                    ModuleIOTalonFX(bl),
                    ModuleIOTalonFX(br)
                )
                vision = Vision(
                    { pose, timestamp, stdDevs -> drive.addVisionMeasurement(pose, timestamp, stdDevs) },
                    VisionIOPhotonVision(VisionConstants.camera0Name, VisionConstants.robotToCamera0),
                    VisionIOPhotonVision(VisionConstants.camera1Name, VisionConstants.robotToCamera1)
                )
                
                intake = Intake(IntakeIOTalonFX())
                singulator = Singulator(SingulatorIOTalonFX())
                elevator = Elevator(ElevatorIOTalonFX())
                effector = Effector(EffectorIOTalonFX())
            }

            Constants.Mode.SIM -> {
                // Sim robot, instantiate physics sim IO implementations
                val fl = TunerConstants.FrontLeft ?: throw IllegalStateException("Front left constants are null")
                val fr = TunerConstants.FrontRight ?: throw IllegalStateException("Front right constants are null")
                val bl = TunerConstants.BackLeft ?: throw IllegalStateException("Back left constants are null")
                val br = TunerConstants.BackRight ?: throw IllegalStateException("Back right constants are null")
                
                drive = Drive(
                    object : GyroIO {},
                    ModuleIOSim(fl),
                    ModuleIOSim(fr),
                    ModuleIOSim(bl),
                    ModuleIOSim(br)
                )
                vision = Vision(
                    { pose, timestamp, stdDevs -> drive.addVisionMeasurement(pose, timestamp, stdDevs) },
                    VisionIOPhotonVisionSim(
                        VisionConstants.camera0Name,
                        VisionConstants.robotToCamera0
                    ) { drive.pose ?: Pose2d() },
                    VisionIOPhotonVisionSim(
                        VisionConstants.camera1Name,
                        VisionConstants.robotToCamera1
                    ) { drive.pose ?: Pose2d() }
                )
                
                val intakeIOSim = IntakeIOSim()
                val singulatorIOSim = SingulatorIOSim()
                val elevatorIOSim = ElevatorIOSim()
                val effectorIOSim = EffectorIOSim()
                
                intake = Intake(intakeIOSim)
                singulator = Singulator(singulatorIOSim)
                elevator = Elevator(elevatorIOSim)
                effector = Effector(effectorIOSim)
                
                // Instantiate Logic-Based Sim
                gamePieceSim = frc.robot.sim.GamePieceSim(intakeIOSim, singulatorIOSim, effectorIOSim)
            }

            else -> {
                // Replayed robot, disable IO implementations
                drive = Drive(
                    object : GyroIO {},
                    object : ModuleIO {},
                    object : ModuleIO {},
                    object : ModuleIO {},
                    object : ModuleIO {}
                )
                vision = Vision(
                    { pose, timestamp, stdDevs -> drive.addVisionMeasurement(pose, timestamp, stdDevs) },
                    object : VisionIO {
                        override fun updateInputs(inputs: VisionIOInputs) {
                            // No-op for replay
                        }
                    }
                )
                
                intake = Intake(object : IntakeIO {})
                singulator = Singulator(object : SingulatorIO {})
                elevator = Elevator(object : ElevatorIO {})
                effector = Effector(object : EffectorIO {})
            }
        }
        
        // Instantiate Superstructure
        superstructure = Superstructure(intake, singulator, elevator, effector)

        // Register Named Commands
        registerNamedCommands()

        // Set up auto routines
        autoChooser = LoggedDashboardChooser<Command?>("Auto Choices", AutoBuilder.buildAutoChooser())

        // Set up SysId routines
        autoChooser.addOption(
            "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive)
        )
        autoChooser.addOption(
            "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive)
        )
        autoChooser.addOption(
            "Drive SysId (Quasistatic Forward)",
            drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward)
        )
        autoChooser.addOption(
            "Drive SysId (Quasistatic Reverse)",
            drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse)
        )
        autoChooser.addOption(
            "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward)
        )
        autoChooser.addOption(
            "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse)
        )
        
        // Configure the button bindings
        configureButtonBindings()
        
        // Register simulation update
        if (Constants.currentMode == Constants.Mode.SIM) {
            Commands.run({ gamePieceSim?.update(0.02) }).ignoringDisable(true).schedule()
        }
    }

    /**
     * Use this method to define your button->command mappings. Buttons can be created by
     * instantiating a [GenericHID] or one of its subclasses ([ ] or [XboxController]), and then passing it to a [ ].
     */
    private fun configureButtonBindings() {
        // Default command, normal field-relative drive
        drive.defaultCommand = DriveCommands.joystickDrive(
            drive,
            { -controller.leftY },
            { -controller.leftX },
            { -controller.rightX })

        // Lock to 0° when A button is held
        controller
            .a()
            .whileTrue(
                DriveCommands.joystickDriveAtAngle(
                    drive,
                    { -controller.leftY },
                    { -controller.leftX },
                    { Rotation2d() })
            )

        // Switch to X pattern when X button is pressed
        controller.x().onTrue(Commands.runOnce({ drive.stopWithX() }, drive))

        // Reset gyro to 0° when B button is pressed
        controller
            .b()
            .onTrue(
                Commands.runOnce(
                    {
                        drive.pose?.let {
                            drive.pose = Pose2d(it.translation, Rotation2d())
                        }
                    },
                    drive
                )
                    .ignoringDisable(true)
            )
            
        // Auto-Aim Suppliers
        val distanceSupplier: () -> Distance = {
            Meters.of(drive.pose?.translation?.getDistance(Constants.Field.CENTER) ?: 0.0)
        }
        
        val targetRotationSupplier: () -> Rotation2d? = {
            drive.pose?.let { pose ->
                val diff = Constants.Field.CENTER.minus(pose.translation)
                Rotation2d(Math.atan2(diff.y, diff.x))
            }
        }
        
        val readyToShootSupplier: () -> Boolean = {
            val pose = drive.pose
            val target = targetRotationSupplier()
            val speeds = drive.chassisSpeeds
            
            val isAimed = if (pose != null && target != null) {
                Math.abs(pose.rotation.minus(target).degrees) < 3.0
            } else {
                false
            }
            
            val isSlowEnough = if (speeds != null) {
                Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) < 1.0
            } else {
                false
            }
            
            isAimed && isSlowEnough
        }
        
        // Superstructure Bindings
        controller.rightTrigger().toggleOnTrue(superstructure.intakeCommand())
        
        // Auto-Aim Shoot Command
        controller.leftTrigger().whileTrue(
            Commands.parallel(
                DriveCommands.joystickDriveAtAngle(
                    drive,
                    { -controller.leftY },
                    { -controller.leftX },
                    targetRotationSupplier
                ),
                superstructure.shootCommand(
                    { superstructure.getShootingState(distanceSupplier()).height },
                    { superstructure.getShootingState(distanceSupplier()).velocity },
                    readyToShootSupplier
                )
            )
        )
        
        controller.povUp().onTrue(superstructure.scoreL4Command())
        controller.povRight().onTrue(superstructure.scoreL3Command())
        controller.povLeft().onTrue(superstructure.scoreL2Command())
        controller.povDown().onTrue(superstructure.scoreL1Command())
        
        // Manual Stop / Cancel
        controller.start().onTrue(superstructure.stopIntakeCommand())
    }
    
    private fun registerNamedCommands() {
        NamedCommands.registerCommand("Intake", superstructure.intakeCommand())
        NamedCommands.registerCommand("ScoreL1", superstructure.scoreL1Command())
        NamedCommands.registerCommand("ScoreL2", superstructure.scoreL2Command())
        NamedCommands.registerCommand("ScoreL3", superstructure.scoreL3Command())
        NamedCommands.registerCommand("ScoreL4", superstructure.scoreL4Command())
        NamedCommands.registerCommand("Shoot", superstructure.shootCommand(
            { Elevator.LEVEL_4 },
            { RotationsPerSecond.of(80.0) }
        ))
    }

    val autonomousCommand: Command?
        /**
         * Use this to pass the autonomous command to the main [Robot] class.
         *
         * @return the command to run in autonomous
         */
        get() = autoChooser.get()
}
