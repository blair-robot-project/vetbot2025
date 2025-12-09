package frc.robot.subsystems.swerve
import choreo.trajectory.SwerveSample
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.configs.TalonFXSConfiguration
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.hardware.TalonFXS
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.NeutralModeValue
import com.revrobotics.spark.SparkBase
import com.revrobotics.spark.SparkLowLevel
import com.revrobotics.spark.SparkMax
import com.revrobotics.spark.config.SparkBaseConfig
import com.revrobotics.spark.config.SparkMaxConfig
import com.studica.frc.AHRS
import edu.wpi.first.epilogue.Logged
import edu.wpi.first.hal.simulation.PWMDataJNI.getPosition
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.controller.PIDController
import edu.wpi.first.math.controller.SimpleMotorFeedforward
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.kinematics.*
import edu.wpi.first.units.Units.Amps
import edu.wpi.first.wpilibj.DutyCycleEncoder
import edu.wpi.first.wpilibj2.command.SubsystemBase
import frc.robot.Constants
import frc.robot.subsystems.swerve.swerveConstants.DRIVE_KA
import frc.robot.subsystems.swerve.swerveConstants.DRIVE_KD
import frc.robot.subsystems.swerve.swerveConstants.DRIVE_KI
import frc.robot.subsystems.swerve.swerveConstants.DRIVE_KP
import frc.robot.subsystems.swerve.swerveConstants.DRIVE_KS
import frc.robot.subsystems.swerve.swerveConstants.DRIVE_KV
import frc.robot.subsystems.swerve.swerveConstants.DRIVE_MOTOR_BL
import frc.robot.subsystems.swerve.swerveConstants.DRIVE_MOTOR_BR
import frc.robot.subsystems.swerve.swerveConstants.DRIVE_MOTOR_FL
import frc.robot.subsystems.swerve.swerveConstants.DRIVE_MOTOR_FR
import frc.robot.subsystems.swerve.swerveConstants.STEER_KS
import frc.robot.subsystems.swerve.swerveConstants.TURN_ENC_CHAN_BL
import frc.robot.subsystems.swerve.swerveConstants.TURN_ENC_CHAN_BR
import frc.robot.subsystems.swerve.swerveConstants.TURN_ENC_CHAN_FL
import frc.robot.subsystems.swerve.swerveConstants.TURN_ENC_CHAN_FR
import frc.robot.subsystems.swerve.swerveConstants.TURN_ENC_OFFSET_BL
import frc.robot.subsystems.swerve.swerveConstants.TURN_ENC_OFFSET_BR
import frc.robot.subsystems.swerve.swerveConstants.TURN_ENC_OFFSET_FL
import frc.robot.subsystems.swerve.swerveConstants.TURN_ENC_OFFSET_FR
import frc.robot.subsystems.swerve.swerveConstants.TURN_KD
import frc.robot.subsystems.swerve.swerveConstants.TURN_KI
import frc.robot.subsystems.swerve.swerveConstants.TURN_KP
import frc.robot.subsystems.swerve.swerveConstants.TURN_MOTOR_BL
import frc.robot.subsystems.swerve.swerveConstants.TURN_MOTOR_BR
import frc.robot.subsystems.swerve.swerveConstants.TURN_MOTOR_FL
import frc.robot.subsystems.swerve.swerveConstants.TURN_MOTOR_FR
import frc.team449.auto.AutoConstants

@Logged
class SwerveDrive(
    val ahrs : AHRS
):SubsystemBase() {

    val driveConfig = TalonFXConfiguration()
    val turnConfig = SparkMaxConfig()
    val turnFXSConfig = TalonFXSConfiguration()


    val kinematics = SwerveDriveKinematics(
        swerveConstants.FL_LOCATION,
        swerveConstants.FR_LOCATION,
        swerveConstants.BL_LOCATION,
        swerveConstants.BR_LOCATION
    )


    val FL = SwerveModuleFXS(
        TalonFX(DRIVE_MOTOR_FL),
        TalonFXS(TURN_MOTOR_FL),
        PIDController(DRIVE_KP, DRIVE_KI, DRIVE_KD),
        PIDController(TURN_KP, TURN_KI,TURN_KD),
        DutyCycleEncoder(TURN_ENC_CHAN_FL, 1.0, TURN_ENC_OFFSET_FL),
        SimpleMotorFeedforward(DRIVE_KS,DRIVE_KV, DRIVE_KA),
        SimpleMotorFeedforward(0.3,0.0,0.0),
    )
    val FR = SwerveModule(
        TalonFX(DRIVE_MOTOR_FR),
        SparkMax(TURN_MOTOR_FR,SparkLowLevel.MotorType.kBrushless),
        PIDController(DRIVE_KP, DRIVE_KI, DRIVE_KD),
        PIDController(TURN_KP, TURN_KI,TURN_KD),
        DutyCycleEncoder(TURN_ENC_CHAN_FR, 1.0, TURN_ENC_OFFSET_FR),
        SimpleMotorFeedforward(DRIVE_KS,DRIVE_KV, DRIVE_KA),
        SimpleMotorFeedforward(0.3,0.0,0.0),
    )

    val BL = SwerveModule(
        TalonFX(DRIVE_MOTOR_BL),
        SparkMax(TURN_MOTOR_BL,SparkLowLevel.MotorType.kBrushless),
        PIDController(DRIVE_KP, DRIVE_KI, DRIVE_KD),
        PIDController(TURN_KP, TURN_KI,TURN_KD),
        DutyCycleEncoder(TURN_ENC_CHAN_BL, 1.0, TURN_ENC_OFFSET_BL),
        SimpleMotorFeedforward(DRIVE_KS,DRIVE_KV, DRIVE_KA),
        SimpleMotorFeedforward(0.3,0.0,0.0),
    )


    val BR = SwerveModule(
        TalonFX(DRIVE_MOTOR_BR),
        SparkMax(TURN_MOTOR_BR,SparkLowLevel.MotorType.kBrushless),
        PIDController(DRIVE_KP, DRIVE_KI, DRIVE_KD),
        PIDController(TURN_KP, TURN_KI,TURN_KD),
        DutyCycleEncoder(TURN_ENC_CHAN_BR, 1.0, TURN_ENC_OFFSET_BR),
        SimpleMotorFeedforward(DRIVE_KS,DRIVE_KV, DRIVE_KA),
        SimpleMotorFeedforward(0.3,0.0,0.0),
    )



    val modules = arrayOf(
        FL.getState() ,
        FR.getState() ,
        BL.getState(),
        BR.getState()
    )





// Choreo Auto stuff

    fun resetOdometry(pose: Pose2d) { odometry.resetPose(pose) }

    @get:Logged
    val xController: PIDController = PIDController(AutoConstants.DEFAULT_X_KP, 0.0, 0.0)

    @get:Logged
    val yController: PIDController = PIDController(AutoConstants.DEFAULT_Y_KP, 0.0, 0.0)

    @get:Logged
    val headingController: PIDController = PIDController(AutoConstants.DEFAULT_ROTATION_KP, 0.0, 0.0).apply {
        enableContinuousInput(-Math.PI , Math.PI)
    }

    @Logged
    var desiredAngle = 0.0

    @Logged
    var desiredOmega = 0.0

    fun followTrajectory(sample: SwerveSample) {
        desiredAngle = MathUtil.angleModulus(sample.heading)
        desiredOmega = sample.omega
        val speeds = ChassisSpeeds(
            sample.vx + xController.calculate(pose.x, sample.x),
            sample.vy + yController.calculate(pose.y, sample.y),
            sample.omega + headingController.calculate(
                pose.rotation.minus(Rotation2d.fromRadians(MathUtil.angleModulus(sample.heading))).radians
            )
        )
        val newSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
            speeds,
            ahrs.rotation2d
        )

        // Apply generated speeds
        setSpeeds(newSpeeds)
    }

    init {
        ahrs.reset()

        turnFXSConfig.CurrentLimits.StatorCurrentLimit = 40.0
        turnFXSConfig.CurrentLimits.StatorCurrentLimit= 80.0
        turnFXSConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake
        turnFXSConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive
        turnFXSConfig.Slot0.kP = TURN_KP
        turnFXSConfig.Slot0.kI = TURN_KI
        turnFXSConfig.Slot0.kD = TURN_KD
        turnFXSConfig.Slot0.kS = STEER_KS

        driveConfig.CurrentLimits.SupplyCurrentLimit = 80.0
        driveConfig.CurrentLimits.StatorCurrentLimit = 40.0

        driveConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive
        driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake
        driveConfig.MotorOutput.DutyCycleNeutralDeadband = swerveConstants.DUTY_CYCLE_DEADBAND

        driveConfig.Feedback.SensorToMechanismRatio = 1 / (swerveConstants.DRIVE_GEARING * swerveConstants.DRIVE_UPR)

        driveConfig.Slot0.kP = swerveConstants.DRIVE_KP
        driveConfig.Slot0.kI = swerveConstants.DRIVE_KI
        driveConfig.Slot0.kD = swerveConstants.DRIVE_KD
        driveConfig.Slot0.kS = swerveConstants.DRIVE_KS
        driveConfig.Slot0.kV = swerveConstants.DRIVE_KV
        driveConfig.Slot0.kA = swerveConstants.DRIVE_KA

        driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true
        driveConfig.CurrentLimits.StatorCurrentLimitEnable = true
        driveConfig.CurrentLimits.StatorCurrentLimit = swerveConstants.DRIVE_STATOR_LIMIT.`in`(Amps)
        driveConfig.CurrentLimits.SupplyCurrentLimit = swerveConstants.DRIVE_SUPPLY_LIMIT.`in`(Amps)

        FL.drive.configurator.apply(driveConfig)
        FR.drive.configurator.apply(driveConfig)
        BL.drive.configurator.apply(driveConfig)
        BR.drive.configurator.apply(driveConfig)


        turnConfig.smartCurrentLimit(80)
        turnConfig.inverted(true)
        turnConfig.idleMode(SparkBaseConfig.IdleMode.kBrake)


        FL.encoder.setInverted(false)
        FR.encoder.setInverted(false)
        BL.encoder.setInverted(false)
        BR.encoder.setInverted(false)



        FL.turn.configurator.apply (turnFXSConfig)

        FR.turn.configure(
            turnConfig,
            SparkBase.ResetMode.kResetSafeParameters,
            SparkBase.PersistMode.kPersistParameters
        )

        BL.turn.configure(
            turnConfig,
            SparkBase.ResetMode.kResetSafeParameters,
            SparkBase.PersistMode.kPersistParameters
        )

        BR.turn.configure(
            turnConfig,
            SparkBase.ResetMode.kResetSafeParameters,
            SparkBase.PersistMode.kPersistParameters
        )


    }

    var moduleStates: Array<SwerveModuleState> = arrayOf(
        SwerveModuleState(),
        SwerveModuleState(),
        SwerveModuleState(),
        SwerveModuleState()
    )



    var gyroHeading :Rotation2d
        get() = Rotation2d.fromDegrees(-ahrs.fusedHeading.toDouble())
        set(value) {
            this.pose = Pose2d(Translation2d(this.pose.x, this.pose.y), value)
        }

    val odometry = SwerveDriveOdometry(
        kinematics,
        gyroHeading,
        arrayOf(
            FL.getPosition(),
            FR.getPosition(),
            BL.getPosition(),
            BR.getPosition()),
        Pose2d()

    )

    var currentSpeeds = ChassisSpeeds()
    var pose :Pose2d = Pose2d()



    //var desiredSpeeds = ChassisSpeeds()

    fun setSpeeds(desiredSpeeds:ChassisSpeeds){

        val desModuleState = this.kinematics.toSwerveModuleStates(desiredSpeeds)

        SwerveDriveKinematics.desaturateWheelSpeeds(desModuleState,4.5) //add as const

        FL.setState(desModuleState[0])
        FR.setState(desModuleState[1])
        BL.setState(desModuleState[2])
        BR.setState(desModuleState[3])


    }



    fun stop() {
        this.setSpeeds(
            ChassisSpeeds(0.0, 0.0, 0.0))
    }

    lateinit var state: SwerveModuleState

    override fun periodic() {
        pose = odometry.update(gyroHeading, arrayOf<SwerveModulePosition>(
                FL.getPosition(),
                FR.getPosition(),
                BL.getPosition(),
                BR.getPosition(),

            ))





    }





}
