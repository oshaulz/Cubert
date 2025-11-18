package frc.robot.subsystems.shooter

object ShooterConstants {
    const val MOTOR_ID = 23
    
    val INVERTED = com.ctre.phoenix6.signals.InvertedValue.CounterClockwise_Positive // Placeholder
    const val GEARBOX_REDUCTION = 1.0 // Placeholder
    const val MOMENT_OF_INERTIA = 0.001 // kg*m^2 Placeholder

    const val KP = 0.1
    const val KI = 0.0
    const val KD = 0.0
    const val KV = 0.12 // Feedforward
    
    const val CURRENT_LIMIT = 40.0
    
    const val TARGET_VELOCITY_RPS = 80.0 // Target speed for shooting
    const val TOLERANCE_RPS = 2.0

    val GEARBOX = edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)
    const val GEAR_RATIO = 1.0
}
