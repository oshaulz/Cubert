package frc.robot

import com.pathplanner.lib.auto.AutoBuilder
import com.pathplanner.lib.auto.NamedCommands
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.Commands
import edu.wpi.first.wpilibj2.command.button.CommandXboxController
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine
import frc.robot.commands.*
import frc.robot.generated.TunerConstants
import frc.robot.subsystems.drive.*
import frc.robot.subsystems.intake.*
import frc.robot.subsystems.collector.*
import frc.robot.subsystems.shooter.*
import frc.robot.subsystems.superstructure.*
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
    private val intake: Intake
    private val collector: Collector
    private val shooter: Shooter
    private val superstructure: Superstructure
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
                intake = Intake(IntakeIOTalonFX())
                collector = Collector(CollectorIOTalonFX())
                shooter = Shooter(ShooterIOTalonFX())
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
                intake = Intake(IntakeIOSim())
                collector = Collector(CollectorIOSim())
                shooter = Shooter(ShooterIOSim())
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
                intake = Intake(object : IntakeIO {})
                collector = Collector(object : CollectorIO {})
                shooter = Shooter(object : ShooterIO {})
                vision = Vision(object : VisionIO {
                    override fun updateInputs(inputs: VisionIO.VisionIOInputs) {
                        // No-op for replay
                    }
                }, drive)
            }
        }

        // Instantiate Superstructure
        superstructure = Superstructure(intake, collector, shooter)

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
        autoChooser.addOption(
            "Intake SysId (Quasistatic Forward)",
            intake.sysIdQuasistatic(SysIdRoutine.Direction.kForward)
        )
        autoChooser.addOption(
            "Intake SysId (Quasistatic Reverse)",
            intake.sysIdQuasistatic(SysIdRoutine.Direction.kReverse)
        )
        autoChooser.addOption(
            "Intake SysId (Dynamic Forward)", intake.sysIdDynamic(SysIdRoutine.Direction.kForward)
        )
        autoChooser.addOption(
            "Intake SysId (Dynamic Reverse)", intake.sysIdDynamic(SysIdRoutine.Direction.kReverse)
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

        // Mechanism Controls
        configureMechanismBindings()
    }
    
    private fun configureMechanismBindings() {
        // Intake
        controller.leftBumper().whileTrue(superstructure.intakeCommand())

        // Shooter
        controller.rightTrigger(0.5).whileTrue(superstructure.shootCommand())
        
        // Eject all
        controller.start().whileTrue(superstructure.ejectCommand())
    }

    private fun registerNamedCommands() {
        NamedCommands.registerCommand("Intake", superstructure.intakeCommand())
        NamedCommands.registerCommand("Shoot", superstructure.shootCommand())
        NamedCommands.registerCommand("Eject", superstructure.ejectCommand())
    }

    val autonomousCommand: Command?
        /**
         * Use this to pass the autonomous command to the main [Robot] class.
         *
         * @return the command to run in autonomous
         */
        get() = autoChooser.get()
}
