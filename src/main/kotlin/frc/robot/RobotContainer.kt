package frc.robot

import com.pathplanner.lib.auto.AutoBuilder
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.button.CommandXboxController
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine
import frc.robot.commands.DriveCommands
import frc.robot.commands.ElevatorCommands
import frc.robot.generated.TunerConstants
import frc.robot.subsystems.drive.*
import frc.robot.subsystems.elevator.*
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
    private val elevator: Elevator
    private val vision: Vision

    // Controller
    private val controller = CommandXboxController(0)

    // Dashboard inputs
    private val autoChooser: LoggedDashboardChooser<Command?>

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
                elevator = Elevator(ElevatorIOTalonFX())
                // TODO: Update camera name to match your PhotonVision camera name
                vision = Vision(VisionIOPhotonVision("cam1"), drive)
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
                elevator = Elevator(ElevatorIOSim())
                // TODO: Update camera name to match your PhotonVision camera name
                vision = Vision(VisionIOSim("cam1") { drive.pose }, drive)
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
                elevator = Elevator(object : ElevatorIO {})
                vision = Vision(object : VisionIO {
                    override fun updateInputs(inputs: VisionIO.VisionIOInputs) {
                        // No-op for replay
                    }
                }, drive)
            }
        }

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
        
        // Elevator SysId routines
        autoChooser.addOption(
            "Elevator SysId (Quasistatic Forward)",
            elevator.sysIdQuasistatic(SysIdRoutine.Direction.kForward)
        )
        autoChooser.addOption(
            "Elevator SysId (Quasistatic Reverse)",
            elevator.sysIdQuasistatic(SysIdRoutine.Direction.kReverse)
        )
        autoChooser.addOption(
            "Elevator SysId (Dynamic Forward)",
            elevator.sysIdDynamic(SysIdRoutine.Direction.kForward)
        )
        autoChooser.addOption(
            "Elevator SysId (Dynamic Reverse)",
            elevator.sysIdDynamic(SysIdRoutine.Direction.kReverse)
        )

        // Configure the button bindings
        configureButtonBindings()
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

        // Elevator controls
        configureElevatorBindings()
    }
    
    /**
     * Configures button bindings for the elevator subsystem.
     */
    private fun configureElevatorBindings() {
        // Move elevator up when Y button is held
        controller.y().whileTrue(ElevatorCommands.moveUp(elevator))
        
        // Move elevator down when Right Bumper is held
        controller.rightBumper().whileTrue(ElevatorCommands.moveDown(elevator))
        
        // Stop elevator when buttons are released (default command)
        elevator.defaultCommand = ElevatorCommands.stop(elevator)
    }

    val autonomousCommand: Command?
        /**
         * Use this to pass the autonomous command to the main [Robot] class.
         *
         * @return the command to run in autonomous
         */
        get() = autoChooser.get()
}
