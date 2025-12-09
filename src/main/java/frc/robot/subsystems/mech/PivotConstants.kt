package frc.robot.subsystems.mech

import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.units.Units.*
import edu.wpi.first.units.measure.Frequency

object PivotConstants {

  const val PIVOT_ID = 20

  const val KP = 15.5
  const val KI = 0.0
  const val KD = 0.0
  const val KS = 0.085813
  const val KV = 0.4//.4941

  val INVERTED = InvertedValue.Clockwise_Positive
  val BRAKE_MODE = NeutralModeValue.Brake


  const val STATOR_LIM = 80.0
  const val SUPPLY_LIM = 40.0



  val STARTING_ANGLE = Degrees.of(90.0)


  val PIVOT_CRUISE_VEL = RotationsPerSecond.of(0.5)
  val PIVOT_MAX_ACCEL = RotationsPerSecondPerSecond.of(1.8)

}