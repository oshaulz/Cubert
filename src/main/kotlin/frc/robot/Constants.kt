package frc.robot

import edu.wpi.first.units.Units.Meters
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj.RobotBase

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
object Constants {
    val simMode: Mode = Mode.SIM
    val currentMode: Mode = if (RobotBase.isReal()) Mode.REAL else simMode

    enum class Mode {
        /** Running on a real robot.  */
        REAL,

        /** Running a physics simulator.  */
        SIM,

        /** Replaying from a log file.  */
        REPLAY
    }

    object Intake {
        const val PIVOT_ID = 8
        const val ROLLER_ID = 9
        const val PIVOT_GEAR_RATIO = 10.0 // Placeholder
        const val ROLLER_GEAR_RATIO = 1.0 // Placeholder
    }

    object Singulator {
        const val ROLLER_ID = 10
        const val CANRANGE_ID = 11
    }

    object Elevator {
        const val LEADER_ID = 12
        const val FOLLOWER_ID = 13
    }

    object Effector {
        const val LAUNCHER_ID = 14
        const val QUEUE_ID = 15
        const val ENTRY_SENSOR_ID = 16
        const val SHOOTER_SENSOR_ID = 17
    }

    object Field {
        val LENGTH: Distance = Meters.of(16.54)
        val WIDTH: Distance = Meters.of(8.21)
        val CENTER = edu.wpi.first.math.geometry.Translation2d(LENGTH.`in`(Meters) / 2.0, WIDTH.`in`(Meters) / 2.0)
    }

    const val TUNING_MODE = true
}
