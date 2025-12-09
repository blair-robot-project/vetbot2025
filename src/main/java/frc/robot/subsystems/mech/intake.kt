//intake, funnel, conveyor

package frc.robot.subsystems.mech

import au.grapplerobotics.LaserCan
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.hardware.TalonFX
import com.revrobotics.ColorMatch
import com.revrobotics.spark.SparkBase
import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import com.revrobotics.spark.config.SparkBaseConfig
import com.revrobotics.spark.config.SparkMaxConfig
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase

class Intake(): SubsystemBase(){

    val leftLasercan = LaserCan(21)
    val rightLasercan = LaserCan(22)


    private val intake = TalonFX(11)
    private val funnel1 = SparkMax(12,SparkLowLevel.MotorType.kBrushless)
    private val funnel2 = SparkMax(13,SparkLowLevel.MotorType.kBrushless)
    private val conveyor = SparkMax(9, SparkLowLevel.MotorType.kBrushless)

    val intakeConfig = TalonFXConfiguration()
    val indexer1Config = SparkMaxConfig()
    val indexer2Config = SparkMaxConfig()
    val conveyorConfig = SparkMaxConfig()




    init {

        intakeConfig.MotorOutput.Inverted = PivotConstants.INVERTED
        intakeConfig.MotorOutput.NeutralMode = PivotConstants.BRAKE_MODE
        intakeConfig.CurrentLimits.StatorCurrentLimit = 40.0
        intakeConfig.CurrentLimits.SupplyCurrentLimit = 80.0

        intake.configurator.apply(
            intakeConfig
        )


        indexer1Config.idleMode(SparkBaseConfig.IdleMode.kBrake)
        indexer2Config.idleMode(SparkBaseConfig.IdleMode.kBrake)
        conveyorConfig.idleMode(SparkBaseConfig.IdleMode.kBrake)

        indexer1Config.inverted(true)
        indexer2Config.inverted(true)
        conveyorConfig.inverted(true)


        funnel1.configure(
            indexer1Config,
            SparkBase.ResetMode.kResetSafeParameters,
            SparkBase.PersistMode.kPersistParameters)

        funnel2.configure(
            indexer2Config,
            SparkBase.ResetMode.kResetSafeParameters,
            SparkBase.PersistMode.kPersistParameters)

        conveyor.configure(
            conveyorConfig,
            SparkBase.ResetMode.kResetSafeParameters,
            SparkBase.PersistMode.kPersistParameters)
    }


     fun intake():Command {
        return run {
            intake.setVoltage(8.0)
            funnel1.setVoltage(5.0)
            funnel2.setVoltage(5.0)
            conveyor.setVoltage(3.0)
        }

    }

    fun runConveyor():Command{
        return runOnce {
            conveyor.setVoltage(5.0)
        }
    }


    fun stop(): Command{
        return runOnce {
            intake.stopMotor()
            funnel1.stopMotor()
            funnel2.stopMotor()
            conveyor.stopMotor()
        }
    }






}