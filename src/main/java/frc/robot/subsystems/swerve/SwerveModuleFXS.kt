package frc.robot.subsystems.swerve

import com.ctre.phoenix6.configs.TalonFXSConfiguration
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.hardware.TalonFXS
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.epilogue.Logged
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.controller.PIDController
import edu.wpi.first.math.controller.SimpleMotorFeedforward
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.kinematics.SwerveModulePosition
import edu.wpi.first.math.kinematics.SwerveModuleState
import edu.wpi.first.units.Units.Amps
import edu.wpi.first.wpilibj.DutyCycleEncoder
import java.util.function.Supplier

@Logged
class SwerveModuleFXS(
    val drive: TalonFX,
    val turn: TalonFXS,
    val drivePID : PIDController,
    val turnPID: PIDController,
    val encoder : DutyCycleEncoder,
    val driveFF : SimpleMotorFeedforward,
    val turnFF : SimpleMotorFeedforward
) {
    init {
        turnPID.enableContinuousInput(-Math.PI, Math.PI)

        val config = TalonFXSConfiguration()

        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake
        config.MotorOutput.DutyCycleNeutralDeadband = swerveConstants.DUTY_CYCLE_DEADBAND

        config.ExternalFeedback.SensorToMechanismRatio = 1 / (swerveConstants.DRIVE_GEARING * swerveConstants.DRIVE_UPR)

        config.Slot0.kP = swerveConstants.TURN_KP
        config.Slot0.kI = swerveConstants.TURN_KI
        config.Slot0.kD = swerveConstants.TURN_KD


        config.CurrentLimits.StatorCurrentLimit = swerveConstants.DRIVE_STATOR_LIMIT.`in`(Amps)
        config.CurrentLimits.SupplyCurrentLimit = swerveConstants.DRIVE_SUPPLY_LIMIT.`in`(Amps)


        turn.configurator.apply(config)
    }

    fun setState(desiredState: SwerveModuleState) {
        desiredState.optimize(Rotation2d(positionSupplier.get()))

        val desiredAngle = MathUtil.angleModulus(desiredState.angle.radians)
        drive.setVoltage(drivePID.calculate(
            //unit change to keep it as meter per sec
            motorToWheelMetersPerSecond( drive.velocity.valueAsDouble), // vel as double returns in rot per sec
            desiredState.speedMetersPerSecond)

                + driveFF.calculate(desiredState.speedMetersPerSecond)
        )

        turn.setVoltage(turnPID.calculate(positionSupplier.get(), desiredAngle) //+ turnFF.calculate(moduleState.angle.rotations)
        )
    }



    // Convert motor RPS to wheel m/s
    private fun motorRpsToMetersPerSecond(rps: Double): Double {
        return (rps / swerveConstants.DRIVE_GEARING) *
                (swerveConstants.WHEEL_RADIUS * 2.0 * Math.PI)
    }


    val positionSupplier = Supplier { encoder.get() * 2 * Math.PI }

    fun motorToWheelMetersPerSecond(rps: Double): Double {
        return (rps / swerveConstants.DRIVE_GEARING) * swerveConstants.DRIVE_UPR
    }




    fun getState(): SwerveModuleState {
        return SwerveModuleState(
            motorRpsToMetersPerSecond(drive.velocity.valueAsDouble),
            Rotation2d(positionSupplier.get())
        )
    }

    fun getPosition(): SwerveModulePosition {
        val wheelMeters =
            drive.position.valueAsDouble *
                    (swerveConstants.WHEEL_RADIUS * 2.0 * Math.PI) /
                    swerveConstants.DRIVE_GEARING

        return SwerveModulePosition(
            wheelMeters,
            Rotation2d(positionSupplier.get())
        )
    }

}