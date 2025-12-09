package frc.robot.subsystems.swerve

import com.ctre.phoenix6.hardware.TalonFX
import com.revrobotics.spark.SparkMax
import edu.wpi.first.epilogue.Logged
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.controller.PIDController
import edu.wpi.first.math.controller.SimpleMotorFeedforward
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.kinematics.SwerveModulePosition
import edu.wpi.first.math.kinematics.SwerveModuleState
import edu.wpi.first.wpilibj.DutyCycleEncoder
import java.util.function.Supplier
import kotlin.text.get
import kotlin.times

@Logged
class SwerveModule(
    val drive: TalonFX,
    val turn: SparkMax,
    val drivePID : PIDController,
    val turnPID: PIDController,
    val encoder : DutyCycleEncoder,
    val driveFF : SimpleMotorFeedforward,
    val turnFF : SimpleMotorFeedforward


) {

    init {
        turnPID.enableContinuousInput(-Math.PI, Math.PI)
        turnPID.reset()

        }



    val positionSupplier = Supplier { encoder.get() * 2 * Math.PI }

    var angleState: Double = 0.0


  //  val wheelCircumference = swerveConstants.WHEEL_RADIUS * 2 * Math.PI

    fun motorToWheelMetersPerSecond(rps: Double): Double {
        return (rps / swerveConstants.DRIVE_GEARING) * swerveConstants.DRIVE_UPR
    }



    fun setState(moduleState: SwerveModuleState) {
        moduleState.optimize(Rotation2d(positionSupplier.get()))

        val desiredAngle = MathUtil.angleModulus(moduleState.angle.radians)

        drive.setVoltage(drivePID.calculate(
            //unit change to seep meter per sec
            motorToWheelMetersPerSecond( drive.velocity.valueAsDouble), // vel as double returns in rot per sec
            moduleState.speedMetersPerSecond)
                + driveFF.calculate(moduleState.speedMetersPerSecond)
        )

        turn.setVoltage(turnPID.calculate(positionSupplier.get(), desiredAngle) //+ turnFF.calculate(moduleState.angle.rotations)
        )
    }

    fun getState(): SwerveModuleState {
        return SwerveModuleState(
            motorToWheelMetersPerSecond( drive.velocity.valueAsDouble),
            Rotation2d.fromRotations(positionSupplier.get())
        )
    }

    fun getPosition(): SwerveModulePosition{
        return SwerveModulePosition(
            drive.position.valueAsDouble /
                    (swerveConstants.DRIVE_UPR * swerveConstants.DRIVE_GEARING),
            Rotation2d.fromRotations(positionSupplier.get())
        )
    }





}