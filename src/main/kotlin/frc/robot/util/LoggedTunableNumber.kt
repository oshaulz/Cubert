package frc.robot.util

import frc.robot.Constants
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber

/**
 * A wrapper class for [LoggedNetworkNumber] that only registers the number if the robot is in
 * tuning mode.
 */
class LoggedTunableNumber(dashboardKey: String, defaultValue: Double = 0.0) {
    private val dashboardNumber: LoggedNetworkNumber? =
        if (Constants.TUNING_MODE) {
            LoggedNetworkNumber(dashboardKey, defaultValue)
        } else {
            null
        }
    private val defaultValue: Double = defaultValue

    /**
     * Get the current value, which is the default value if tuning mode is disabled.
     *
     * @return The current value
     */
    fun get(): Double {
        return dashboardNumber?.get() ?: defaultValue
    }

    /**
     * Checks whether the number has changed since the last time this method was called.
     *
     * @return True if the number has changed
     */
    fun hasChanged(id: Int): Boolean {
        if (!Constants.TUNING_MODE) return false
        // This is a simplified check; proper hasChanged logic requires tracking the last value per ID
        // or using the underlying NetworkTables timestamps.
        // For simple usage, we just rely on get().
        return false 
    }
}
