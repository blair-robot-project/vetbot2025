package frc.team449

import choreo.auto.AutoChooser
import com.studica.frc.AHRS
import edu.wpi.first.epilogue.Logged
import edu.wpi.first.epilogue.NotLogged
import edu.wpi.first.wpilibj.PowerDistribution
import edu.wpi.first.wpilibj.smartdashboard.Field2d
import edu.wpi.first.wpilibj2.command.button.CommandXboxController
import frc.robot.Constants
import frc.robot.commands.SwerveCommand
import frc.robot.subsystems.mech.Intake
import frc.robot.subsystems.mech.Pivot
import frc.robot.subsystems.mech.Shooter
import frc.robot.subsystems.swerve.SwerveDrive
// import frc.team449.subsystems.superstructure.BIT.BuiltInTests

@Logged
class Robot {

  // Driver/Operator Controllers
  @get:NotLogged
  val driveController: CommandXboxController = CommandXboxController(0)

  val field = Field2d()

  // NavX
  val ahrs: AHRS = AHRS(AHRS.NavXComType.kMXP_SPI)

  val powerDistribution: PowerDistribution =
    PowerDistribution(
      Constants.PDH_CAN,
      PowerDistribution.ModuleType.kRev,
    )

  @get:NotLogged
  val drive: SwerveDrive = SwerveDrive(ahrs)

  val autoChooser = AutoChooser()

  @get:NotLogged
  val driveCommand: SwerveCommand = SwerveCommand(drive, driveController)

  @get:NotLogged
  val intake = Intake()

  @get:NotLogged
  val pivot = Pivot()

  @get:NotLogged
  val shooter = Shooter()


}
