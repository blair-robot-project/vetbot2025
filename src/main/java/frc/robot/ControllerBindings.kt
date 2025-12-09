package frc.robot

import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj2.command.*
import edu.wpi.first.wpilibj2.command.button.CommandXboxController
import frc.team449.Robot
import kotlin.jvm.optionals.getOrNull
import kotlin.math.PI

class ControllerBindings(
  private val driveController: CommandXboxController,
  private val robot: Robot,
) {
  private fun robotBindings() {
    manualPivotDown()
    manualPivotUp()
    pivotUp()
    pivotDown()
  }

  private fun characterizationBindings() {
  }

  private fun nonRobotBindings() {
    /** NOTE: If you want to see simulated vision convergence times with this function, go to simulationPeriodic in
     * RobotBase and change the passed in pose to it.simulationPeriodic to robot.drive.odometryPose
     */
//    if (RobotBase.isSimulation()) resetOdometrySim()

    resetGyro()
  }

/** driver controller dpad **/
  // povUp

  private fun resetGyro() {
    driveController.povUp().onTrue(
      ConditionalCommand(
        InstantCommand({ robot.drive.gyroHeading = Rotation2d(PI) }),
        InstantCommand({ robot.drive.gyroHeading = Rotation2d() }),
      ) { DriverStation.getAlliance().getOrNull() == DriverStation.Alliance.Red },
    )
  }

  private fun pivotDown() {
    driveController.rightTrigger().onTrue(
      robot.pivot.pivotDown(),
    )
  }

  private fun pivotUp() {
    driveController.rightBumper().onTrue(
      robot.pivot.pivotUp(),
    )
  }

  private fun manualPivotUp() {
    driveController.leftBumper().onTrue(
      robot.pivot.manualUp(),
    )
  }

  private fun manualPivotDown() {
    driveController.leftTrigger().onTrue(
      robot.pivot.manualDown(),
    )
  }

  /** Try not to touch, just add things to the robot or nonrobot bindings */
  fun bindButtons() {
    println("Binding Buttons")
    nonRobotBindings()
    println("\tBound non robot bindings")
    robotBindings()
    println("\tBound robot bindings")
    characterizationBindings()
    println("\tBound characterization bindings")
  }
}
