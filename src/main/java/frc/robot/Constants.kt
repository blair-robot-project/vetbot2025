package frc.robot

import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.util.Units
import kotlin.math.PI

/*
 * The Constants file provides a convenient place for teams to hold robot-wide
 * numerical or boolean constants. This file should not be used for any other purpose.
 * All String, Boolean, and numeric (Int, Long, Float, Double) constants should use
 * `const` definitions. Other constant types should use `val` definitions.
 */

object Constants {

    const val DRIVER_CONTROLLER_PORT = 0

    const val PDH_CAN = 1

    /** Controller Configurations */
    const val ROT_RATE_LIMIT = 17.27 * PI
    const val NEG_ROT_RATE_LIM = -27.5 * PI
    const val DRIVE_RADIUS_DEADBAND = .125
    const val ROTATION_DEADBAND = .125
    val SNAP_TO_ANGLE_TOLERANCE_RAD = Units.degreesToRadians(3.5)


    /** Drive Configuration */
    val MAX_LINEAR_SPEED = 4.5 // m/s
    const val MAX_ROT_SPEED = 4.9496 * PI / 4 // r ad/s

    const val USE_ACCEL_LIMIT = true

    val MAX_ACCEL = 25.0

    val INITIAL_POSE = Pose2d(0.0, 0.0, Rotation2d())

    init {
        println("Drive Max Accel: $MAX_ACCEL")
    }

    const val LOOP_TIME = 0.020

    /** PID controller for snap to angle turning */
    val SNAP_KP = 5.85
    val SNAP_KI = 0.0
    val SNAP_KD = 0.0

    const val ALIGN_ROT_SPEED = 7 * PI / 2

}



