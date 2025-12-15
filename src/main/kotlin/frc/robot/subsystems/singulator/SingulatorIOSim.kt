package frc.robot.subsystems.singulator

import edu.wpi.first.units.Units.Volts
import edu.wpi.first.units.measure.Voltage
import edu.wpi.first.wpilibj.simulation.DCMotorSim
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.math.system.plant.LinearSystemId
import edu.wpi.first.math.util.Units

/**
 * Simulation implementation of the Singulator IO.
 */
class SingulatorIOSim : SingulatorIO {
    private val rollerMotor = DCMotor.getKrakenX60Foc(1)
    private val rollerPlant = LinearSystemId.createDCMotorSystem(rollerMotor, 0.001, 1.0)
    private val rollerSim = DCMotorSim(rollerPlant, rollerMotor, 1.0, 0.0)
    
    private var appliedVolts = 0.0
    private var simulatedDistance = 1.0 // Default to far away
    private var rangeValid = true

    override fun updateInputs(inputs: SingulatorIO.SingulatorIOInputs) {
        rollerSim.setInput(appliedVolts)
        rollerSim.update(0.02)

        inputs.rollerVelocityRps = Units.radiansToRotations(rollerSim.angularVelocityRadPerSec)
        inputs.rollerAppliedVolts = appliedVolts
        inputs.rollerCurrentAmps = rollerSim.currentDrawAmps
        inputs.rollerTempCelcius = 0.0

        inputs.distanceMeters = simulatedDistance
        inputs.isRangeValid = rangeValid
    }

    override fun setRollerVoltage(volts: Voltage) {
        appliedVolts = volts.`in`(Volts)
    }

    fun setRange(meters: Double, isValid: Boolean = true) {
        simulatedDistance = meters
        rangeValid = isValid
    }
}
