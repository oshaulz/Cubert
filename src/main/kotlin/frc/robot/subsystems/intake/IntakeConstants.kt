package frc.robot.subsystems.intake

import com.ctre.phoenix6.signals.InvertedValue
import edu.wpi.first.math.system.plant.DCMotor

object IntakeConstants {
    // --- Pivot Constants ---
    const val PIVOT_MOTOR_ID = 20
    const val PIVOT_CURRENT_LIMIT = 40.0
    val PIVOT_INVERTED = InvertedValue.CounterClockwise_Positive
    val PIVOT_GEARBOX = DCMotor.getKrakenX60Foc(1)
    const val PIVOT_GEAR_RATIO = 50.0 // High reduction for pivot
    const val PIVOT_LENGTH_METERS = 0.5
    const val PIVOT_MASS_KG = 5.0
    const val PIVOT_MIN_ANGLE_RAD = 0.0
    const val PIVOT_MAX_ANGLE_RAD = 1.57 // 90 deg
    
    const val PIVOT_DEPLOY_RAD = 1.5
    const val PIVOT_STOW_RAD = 0.1
    const val PIVOT_TOLERANCE_RAD = 0.1
    
    const val PIVOT_KP = 2.0
    const val PIVOT_KI = 0.0
    const val PIVOT_KD = 0.0
    const val PIVOT_KV = 0.12 // Placeholder Feedforward
    const val PIVOT_KA = 0.0  // Placeholder Acceleration Feedforward
    const val PIVOT_KS = 0.0  // Static Feedforward
    const val PIVOT_KG = 0.0  // Gravity Feedforward
    
    const val PIVOT_MM_CRUISE_VELOCITY = 1.0 // Rotations per second
    const val PIVOT_MM_ACCELERATION = 2.0 // Rotations per second^2
    const val PIVOT_MM_JERK = 10.0 // Rotations per second^3

    // --- Roller Constants ---
    const val ROLLER_MOTOR_ID = 21
    const val ROLLER_CURRENT_LIMIT = 40.0
    val ROLLER_INVERTED = InvertedValue.Clockwise_Positive
    val ROLLER_GEARBOX = DCMotor.getKrakenX60Foc(1)
    const val ROLLER_GEAR_RATIO = 3.0
    
    const val ROLLER_INTAKE_VOLTAGE = 8.0
    const val ROLLER_EJECT_VOLTAGE = -8.0
    const val ROLLER_HOLD_VOLTAGE = 1.0
}
