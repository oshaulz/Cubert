package frc.robot.subsystems.elevator

import com.ctre.phoenix6.signals.InvertedValue
import edu.wpi.first.math.system.plant.DCMotor

/**
 * Constants for the elevator subsystem.
 * All physical, control, and configuration constants are centralized here.
 */
object ElevatorConstants {
    // Physical constants
    const val GEAR_RATIO = 10.0 // Motor rotations to drum rotations
    const val DRUM_RADIUS_METERS = 0.025 // 25mm radius drum
    const val CARRIAGE_MASS_KG = 5.0 // Mass of elevator carriage
    const val MIN_HEIGHT_METERS = 0.0 // Minimum elevator height in meters
    const val MAX_HEIGHT_METERS = 2.0 // Maximum elevator height in meters
    
    // Motor configuration
    const val MOTOR_ID = 10 // CAN ID - change to match your hardware
    
    // PID constants
    const val KP = 0.5
    const val KI = 0.0
    const val KD = 0.0
    const val KV = 0.0
    
    // Velocity PID constants (for simulation)
    const val VELOCITY_KP = 0.1
    const val VELOCITY_KD = 0.0
    
    // Control constants
    const val SPEED_METERS_PER_SEC = 0.5 // Speed for manual control
    const val CURRENT_LIMIT = 40.0 // Stator current limit in amps
    const val CRUISE_VELOCITY = 50.0 // Motion magic cruise velocity (rotations per second)
    const val ACCELERATION = 100.0 // Motion magic acceleration (rotations per second squared)
    
    // Inversion
    val INVERTED = InvertedValue.CounterClockwise_Positive
    
    // Motor type
    val GEARBOX: DCMotor = DCMotor.getKrakenX60Foc(1)
    
    // Limit switch DIO ports (set to -1 if not connected)
    const val TOP_LIMIT_SWITCH_DIO = -1 // Change to actual DIO port if connected
    const val BOTTOM_LIMIT_SWITCH_DIO = -1 // Change to actual DIO port if connected
    
    // Control deadbands
    const val POSITION_DEADBAND_METERS = 0.01 // Deadband for position control
    const val VELOCITY_DEADBAND_METERS_PER_SEC = 0.01 // Deadband for velocity control
    
    // Preset positions
    object Presets {
        const val BOTTOM = MIN_HEIGHT_METERS
        const val MID = (MIN_HEIGHT_METERS + MAX_HEIGHT_METERS) / 2.0
        const val TOP = MAX_HEIGHT_METERS
    }
}

