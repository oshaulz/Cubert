package frc.robot.subsystems.collector

import com.ctre.phoenix6.signals.InvertedValue

object CollectorConstants {
    const val MOTOR_ID = 22
    
    val INVERTED = com.ctre.phoenix6.signals.InvertedValue.CounterClockwise_Positive // Placeholder
    const val GEARBOX_REDUCTION = 1.0 // Placeholder
    
    const val CURRENT_LIMIT = 30.0
    
    const val COLLECT_VOLTAGE = 6.0
    const val EJECT_VOLTAGE = -6.0
    
    val GEARBOX = edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)
    const val GEAR_RATIO = 5.0
}
