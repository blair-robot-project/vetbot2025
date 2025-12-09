//intake pivot

package frc.robot.subsystems.mech
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.controls.PositionVoltage
import com.ctre.phoenix6.hardware.TalonFX
import edu.wpi.first.epilogue.Logged
import edu.wpi.first.units.Units.*
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import frc.robot.subsystems.mech.PivotConstants.PIVOT_ID
import java.lang.Math.PI
import java.util.function.Supplier

@Logged
class Pivot() : SubsystemBase() {
  val motor: TalonFX = TalonFX(PIVOT_ID)
  val config = TalonFXConfiguration()

  init {
    config.MotorOutput.Inverted = PivotConstants.INVERTED
    config.MotorOutput.NeutralMode = PivotConstants.BRAKE_MODE
    config.MotorOutput.DutyCycleNeutralDeadband = 0.001

    config.CurrentLimits.StatorCurrentLimitEnable = true
    config.CurrentLimits.SupplyCurrentLimitEnable = true
    config.CurrentLimits.StatorCurrentLimit = PivotConstants.STATOR_LIM
    config.CurrentLimits.SupplyCurrentLimit = PivotConstants.SUPPLY_LIM

    config.Slot0.kP = PivotConstants.KP
    config.Slot0.kI = PivotConstants.KI
    config.Slot0.kD = PivotConstants.KD
    config.Slot0.kS = PivotConstants.KS
    config.Slot0.kV = PivotConstants.KV

    config.MotionMagic.MotionMagicCruiseVelocity = PivotConstants.PIVOT_CRUISE_VEL.`in`(RadiansPerSecond)
    config.MotionMagic.MotionMagicAcceleration = PivotConstants.PIVOT_MAX_ACCEL.`in`(RadiansPerSecondPerSecond)

  }

  val positionSupplier = Supplier { motor.position.valueAsDouble }


  private val request: MotionMagicVoltage = MotionMagicVoltage(
    PivotConstants.STARTING_ANGLE.`in`(Radians)
  ).withEnableFOC(false)


  fun setPosition(position: Double): Command {
    return this.runOnce {
      motor.setControl(
        request
          .withPosition(position)
      )
    }
  }

  fun pivotDown():Command{
    return setPosition(0.0)
      .andThen(hold())
  }

  fun pivotUp():Command{
    return setPosition(PI/2)
      .andThen(hold())
  }


  fun manualDown(): Command {
    return this.run {
      motor.setVoltage(-0.5)
      request.Position = positionSupplier.get()
    }
  }

  fun manualUp(): Command {
    return this.run {
      motor.setVoltage(0.5)
      request.Position = positionSupplier.get()
    }
  }

  fun hold(): Command {
    return this.runOnce {
      motor.setControl(
        PositionVoltage(request.Position)
      )
    }
  }



  fun stop(): Command {
    return this.runOnce { motor.stopMotor() }
  }

}
