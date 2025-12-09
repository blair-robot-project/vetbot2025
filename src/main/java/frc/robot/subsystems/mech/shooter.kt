//shooter and indexer

package frc.robot.subsystems.mech
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.hardware.TalonFX
import com.revrobotics.spark.SparkBase
import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import com.revrobotics.spark.config.SparkBaseConfig
import com.revrobotics.spark.config.SparkMaxConfig
import edu.wpi.first.epilogue.Logged
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase

@Logged

class Shooter():SubsystemBase(){
    val shooter =  TalonFX(16)
    val indexer1 =  SparkMax(14, SparkLowLevel.MotorType.kBrushless)
    val indexer2 =  SparkMax(15, SparkLowLevel.MotorType.kBrushless)


    val shooterConfig = TalonFXConfiguration()
    val indexer1Config = SparkMaxConfig()
    val indexer2Config = SparkMaxConfig()




    init {

        shooterConfig.MotorOutput.Inverted = PivotConstants.INVERTED
        shooterConfig.MotorOutput.NeutralMode = PivotConstants.BRAKE_MODE
        shooterConfig.CurrentLimits.StatorCurrentLimit = 40.0
        shooterConfig.CurrentLimits.SupplyCurrentLimit = 80.0

        shooter.configurator.apply(
            shooterConfig
        )

        indexer1Config.idleMode(SparkBaseConfig.IdleMode.kBrake)
        indexer1Config.inverted(true)

        indexer2Config.idleMode(SparkBaseConfig.IdleMode.kBrake)
        indexer2Config.inverted(false)


        indexer1.configure(
            indexer1Config,
            SparkBase.ResetMode.kResetSafeParameters,
            SparkBase.PersistMode.kPersistParameters)

        indexer2.configure(
            indexer2Config,
            SparkBase.ResetMode.kResetSafeParameters,
            SparkBase.PersistMode.kPersistParameters)
    }





    fun shoot():Command{
        return runOnce{
            shooter.setVoltage(8.0)
            indexer1.setVoltage(6.0)
            indexer2.setVoltage(6.0)
        }

    }


    fun indexer():Command{
        return runOnce{
            indexer1.setVoltage(6.0)
            indexer2.setVoltage(6.0)
        }

    }





    fun stop():Command{
        return runOnce{
            shooter.stopMotor()
            indexer1.stopMotor()
            indexer2.stopMotor()
        }

    }





}
