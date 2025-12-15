package frc.robot.sim

import frc.robot.subsystems.effector.EffectorIOSim
import frc.robot.subsystems.intake.IntakeIOSim
import frc.robot.subsystems.singulator.SingulatorIOSim
import org.littletonrobotics.junction.Logger

/**
 * Logic-based simulation for game pieces.
 * Simulates the flow of game pieces through the Intake, Singulator, and Effector.
 */
class GamePieceSim(
    private val intakeIO: IntakeIOSim,
    private val singulatorIO: SingulatorIOSim,
    private val effectorIO: EffectorIOSim
) {
    // Game Pieces
    // A list of progress values (0.0 to 1.0) for each slot
    // 0.0 = Entry, 1.0 = Exit/Next Slot
    private val singulatorPieces = ArrayList<Double>()
    private val effectorQueue = ArrayList<Double>()
    private val effectorShooter = ArrayList<Double>()

    // Simulation Constants
    private val SINGULATOR_TRAVEL_TIME = 0.5 // seconds
    private val EFFECTOR_ENTRY_TIME = 0.3 // seconds
    private val EFFECTOR_STORE_TIME = 0.3 // seconds
    
    // Sensor Thresholds
    private val SENSOR_DETECT_METERS = 0.05
    private val SENSOR_EMPTY_METERS = 1.0

    /** Updates the simulation state. */
    fun update(dtSeconds: Double) {
        val intakeInputs = frc.robot.subsystems.intake.IntakeIO.IntakeIOInputs()
        val singulatorInputs = frc.robot.subsystems.singulator.SingulatorIO.SingulatorIOInputs()
        val effectorInputs = frc.robot.subsystems.effector.EffectorIO.EffectorIOInputs()
        
        intakeIO.updateInputs(intakeInputs)
        singulatorIO.updateInputs(singulatorInputs)
        effectorIO.updateInputs(effectorInputs)

        // 1. Intake -> Singulator Logic
        // Infinite Source assumption for now if Intake running
        // If Intake running AND Singulator Intake running -> Spawn piece in Singulator
        if (intakeInputs.rollerAppliedVolts > 2.0 && singulatorInputs.rollerAppliedVolts > 2.0) {
            // Check if Singulator has space (max 1)
            // And ensure we don't spawn continuously (rate limit or check if one is already at start)
            val isEntranceClear = singulatorPieces.none { it < 0.2 }
            if (singulatorPieces.size < 1 && isEntranceClear) {
                singulatorPieces.add(0.0) // Spawn at 0
            }
        }

        // 2. Singulator Travel
        val singulatorSpeed = singulatorInputs.rollerVelocityRps / 60.0 // Normalized speed factor
        val singulatorMove = if (singulatorInputs.rollerAppliedVolts > 0) 1.0 else if (singulatorInputs.rollerAppliedVolts < 0) -1.0 else 0.0
        
        // Move pieces in Singulator
        val singulatorIter = singulatorPieces.iterator()
        while (singulatorIter.hasNext()) {
            val idx = singulatorPieces.indexOf(singulatorIter.next())
            var progress = singulatorPieces[idx]
            
            if (singulatorMove > 0) {
                progress += (dtSeconds / SINGULATOR_TRAVEL_TIME)
            } else if (singulatorMove < 0) {
                progress -= (dtSeconds / SINGULATOR_TRAVEL_TIME)
            }
            
            singulatorPieces[idx] = progress.coerceIn(0.0, 1.5) // Allow overshot
            
            // Handoff: Singulator -> Effector
            if (progress > 1.0) {
                // If Effector Queue is running (Intaking)
                if (effectorInputs.queueAppliedVolts > 0) {
                    // Move to Effector
                    effectorQueue.add(0.0)
                    singulatorIter.remove()
                    continue
                } else {
                    // Blocked at exit
                    singulatorPieces[idx] = 1.0
                }
            }
        }

        // 3. Effector Queue Travel
        // Split into Entry Zone and Storage Zone?
        // Let's simplify: Effector has 2 slots physically? 
        // "Effector can hold multiple cubes" - likely 2.
        // Queue moves pieces from Entry -> Shooter
        
        // Let's model it as a continuous track.
        // 0.0 = Entry Sensor
        // 1.0 = Shooter Sensor (Ready to shoot)
        
        val queueMove = if (effectorInputs.queueAppliedVolts > 0) 1.0 else if (effectorInputs.queueAppliedVolts < 0) -1.0 else 0.0
        
        val effectorIter = effectorQueue.iterator()
        while (effectorIter.hasNext()) {
            val idx = effectorQueue.indexOf(effectorIter.next())
            var progress = effectorQueue[idx]
            
            if (queueMove > 0) {
                progress += (dtSeconds / EFFECTOR_ENTRY_TIME)
            }
            
            // Check Collision with next piece?
            // Simplified: If > 1.0, wait.
            
            if (progress > 1.0) {
                // Reached Shooter Position
                // If Shooting -> Eject
                if (effectorInputs.launcherVelocityRps > 10.0 && effectorInputs.queueAppliedVolts > 0) {
                    // Shot!
                    effectorIter.remove()
                    continue
                } else {
                    // Stop at Shooter Sensor
                    progress = 1.0
                }
            }
            
            effectorQueue[idx] = progress
        }
        
        // 4. Update Sensors
        // Singulator Sensor: Detects if piece is > 0.5 (arbitrary placement)
        // Let's say sensor is at the end (1.0) for "holding" logic?
        // Prompt said "singulator passes... if there is space... hold it still."
        // "Singulator... CANrange" usually detects presence. 
        // Let's assume sensor is near the end (0.8-1.0).
        val singulatorSensorBlocked = singulatorPieces.any { it > 0.8 }
        singulatorIO.setRange(if (singulatorSensorBlocked) SENSOR_DETECT_METERS else SENSOR_EMPTY_METERS)
        
        // Effector Entry Sensor: 0.0 to 0.2
        val entryBlocked = effectorQueue.any { it < 0.3 }
        
        // Effector Shooter Sensor: 0.9 to 1.0
        val shooterBlocked = effectorQueue.any { it > 0.9 }
        
        effectorIO.setRanges(
            if (entryBlocked) SENSOR_DETECT_METERS else SENSOR_EMPTY_METERS,
            if (shooterBlocked) SENSOR_DETECT_METERS else SENSOR_EMPTY_METERS
        )
        
        // Visual Logging
        Logger.recordOutput("Sim/SingulatorPieces", singulatorPieces.toDoubleArray())
        Logger.recordOutput("Sim/EffectorPieces", effectorQueue.toDoubleArray())
    }
}
