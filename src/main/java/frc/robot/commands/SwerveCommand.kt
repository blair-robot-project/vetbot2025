package frc.robot.commands

import edu.wpi.first.epilogue.Logged
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.button.CommandXboxController
import frc.robot.subsystems.swerve.SwerveDrive
import kotlin.math.*

@Logged
class SwerveCommand(
  val drive: SwerveDrive,
  val driverController: CommandXboxController
): Command() {

  init {
    addRequirements(drive)
  }

  override fun execute() {
    val xDead = MathUtil.applyDeadband(driverController.leftY,0.1)
    val yDead = MathUtil.applyDeadband(driverController.leftX,0.1)

    drive.setSpeeds(
      ChassisSpeeds(
        xDead * 3.0,
        yDead * 3.0,
        driverController.rightX * 2 * PI)

    )
  }

}