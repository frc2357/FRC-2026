package first.robot.mechanisms.swerve;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Percent;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Value;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import first.robot.mechanisms.swerve.TunerConstants.TunerSwerveDrivetrain;
import first.robot.util.AllianceFlipUtil;
import first.robot.util.MatchInfo;
import first.robot.vision.CameraInterface.SwervePoseEstimate;
import java.util.Optional;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Dimensionless;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;

@Logged
public class Swerve extends TunerSwerveDrivetrain implements Mechanism {

  // Faster than the robot loop so the sim's PID gains behave like the real ones.
  private static final Time SIM_LOOP_PERIOD = Seconds.of(0.004);

  private static final Rotation2d BLUE_ALLIANCE_PERSPECTIVE_ROTATION = Rotation2d.ZERO;
  private static final Rotation2d RED_ALLIANCE_PERSPECTIVE_ROTATION = Rotation2d.PI;

  private final TelemetryTable m_telemetry = Telemetry.getTable("Swerve");
  private Notifier m_simNotifier = null;
  private double m_lastSimTimeSeconds;

  private Dimensionless m_translationModifier = Percent.of(100);
  private Dimensionless m_rotationModifier = Percent.of(100);
  // Null until configNeutralMode is first called, which Epilogue can't log; see isCoastMode().
  @NotLogged
  private NeutralModeValue m_currentNeutralMode;

  private final SwerveRequest.FieldCentric m_driveFieldCentric =
    new SwerveRequest.FieldCentric().withDriveRequestType(DriveRequestType.Velocity);
  private final SwerveRequest.SwerveDriveBrake m_brakeX = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.FieldCentricFacingAngle m_driveAtAngle =
    new SwerveRequest.FieldCentricFacingAngle()
      .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective)
      .withHeadingPID(
        SwerveConstants.HEADING_CONTROLLER_P,
        SwerveConstants.HEADING_CONTROLLER_I,
        SwerveConstants.HEADING_CONTROLLER_D
      )
      .withDriveRequestType(DriveRequestType.Velocity);

  public Swerve(
    SwerveDrivetrainConstants drivetrainConstants,
    SwerveModuleConstants<?, ?, ?>... modules
  ) {
    super(drivetrainConstants, modules);
    if (Utils.isSimulation()) {
      startSimThread();
    }
    // An operator control (coast the drive to push the robot), not a tuned value.
    Tunables.publishBoolean(
      "Swerve/isCoastMode",
      this::isCoastMode,
      isCoast -> configNeutralMode(isCoast ? NeutralModeValue.Coast : NeutralModeValue.Brake)
    );
  }

  private void startSimThread() {
    m_lastSimTimeSeconds = Utils.getCurrentTimeSeconds();
    m_simNotifier = new Notifier(() -> {
      final double currentTimeSeconds = Utils.getCurrentTimeSeconds();
      double deltaTimeSeconds = currentTimeSeconds - m_lastSimTimeSeconds;
      m_lastSimTimeSeconds = currentTimeSeconds;
      updateSimState(deltaTimeSeconds, RobotController.getBatteryVoltage());
    });
    m_simNotifier.startPeriodic(SIM_LOOP_PERIOD.in(Seconds));
  }

  // Phoenix wants timestamps in its own timebase, but vision timestamps are FPGA time. Phoenix
  // 26.70 removed Utils.fpgaToCurrentTime, so apply the same clock offset here.
  private static double fpgaToCurrentTime(double fpgaTimestampSeconds) {
    return fpgaTimestampSeconds + (Utils.getCurrentTimeSeconds() - Timer.getTimestamp());
  }

  @Override
  public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
    super.addVisionMeasurement(visionRobotPoseMeters, fpgaToCurrentTime(timestampSeconds));
  }

  @Override
  public void addVisionMeasurement(
    Pose2d visionRobotPoseMeters,
    double timestampSeconds,
    Matrix<N3, N1> visionMeasurementStdDevs
  ) {
    super.addVisionMeasurement(
      visionRobotPoseMeters,
      fpgaToCurrentTime(timestampSeconds),
      visionMeasurementStdDevs
    );
  }

  public void addVisionMeasurement(SwervePoseEstimate estimate) {
    addVisionMeasurement(estimate.pose(), estimate.timestamp(), estimate.stdDevs());
  }

  @Override
  public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
    return super.samplePoseAt(fpgaToCurrentTime(timestampSeconds));
  }

  public void resetHeading(Rotation2d heading) {
    super.resetRotation(heading);
  }

  /** Sets the pose as given, with no alliance flipping. */
  public void setFieldRelativePose2d(Pose2d poseToSet) {
    super.resetPose(poseToSet);
  }

  /** Sets the translation as given, with no alliance flipping. */
  public void setFieldRelativeTranslation2d(Translation2d translationToSet) {
    super.resetTranslation(translationToSet);
  }

  public Pose2d getFieldRelativePose2d() {
    return super.getState().Pose;
  }

  /** The pose flipped so it is always relative to the blue origin. */
  public Pose2d getAllianceRelativePose2d() {
    return AllianceFlipUtil.apply(getFieldRelativePose2d());
  }

  public ChassisVelocities getCurrentRobotRelativeSpeeds() {
    return super.getState().Velocity;
  }

  public ChassisVelocities getCurrentFieldRelativeSpeeds() {
    return getCurrentRobotRelativeSpeeds()
      .toFieldRelative(getFieldRelativePose2d().getRotation());
  }

  private void setDriveModifiers(Dimensionless translation, Dimensionless rotation) {
    m_translationModifier = translation;
    m_rotationModifier = rotation;
  }

  public Dimensionless getTranslationModifier() {
    return m_translationModifier;
  }

  public Dimensionless getRotationModifier() {
    return m_rotationModifier;
  }

  public void setOperatorForwardDirection(Alliance alliance) {
    setOperatorForwardDirection(
      alliance == Alliance.RED
        ? RED_ALLIANCE_PERSPECTIVE_ROTATION
        : BLUE_ALLIANCE_PERSPECTIVE_ROTATION
    );
  }

  public boolean isCoastMode() {
    return m_currentNeutralMode == NeutralModeValue.Coast;
  }

  @Override
  public StatusCode configNeutralMode(NeutralModeValue neutralModeValue) {
    m_currentNeutralMode = neutralModeValue;
    return super.configNeutralMode(neutralModeValue);
  }

  private void driveFieldRelative(
    LinearVelocity x,
    LinearVelocity y,
    AngularVelocity rotationalRate
  ) {
    setControl(
      m_driveFieldCentric
        .withVelocityX(x.times(m_translationModifier))
        .withVelocityY(y.times(m_translationModifier))
        .withRotationalRate(rotationalRate.times(m_rotationModifier))
    );
  }

  private void driveAtAngle(LinearVelocity x, LinearVelocity y, Rotation2d angle) {
    setControl(
      m_driveAtAngle
        .withVelocityX(x.times(m_translationModifier))
        .withVelocityY(y.times(m_translationModifier))
        .withTargetDirection(AllianceFlipUtil.apply(angle))
        .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective)
        .withMaxAbsRotationalRate(SwerveConstants.MAX_DRIVE_AT_ANGLE_ANGULAR_RATE)
    );
  }

  private void brakeX() {
    setControl(m_brakeX);
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopMotors() {
    driveFieldRelative(MetersPerSecond.zero(), MetersPerSecond.zero(), RadiansPerSecond.zero());
    for (SwerveModule<TalonFX, TalonFX, CANcoder> module : super.getModules()) {
      module.getDriveMotor().stopMotor();
      module.getSteerMotor().stopMotor();
    }
  }

  /**
   * Field-relative joystick drive with slew-limited translation. Stops the motors when every input
   * is exactly zero. Meant as the default command, so it runs at the lowest priority (plan D7).
   */
  public Command driveWithJoysticks(
    Supplier<Dimensionless> x,
    Supplier<Dimensionless> y,
    Supplier<Dimensionless> rotation
  ) {
    return run(coro -> {
      SlewRateLimiter limiterX = new SlewRateLimiter(SwerveConstants.SLEW_RATE_LIMIT_PER_SECOND);
      SlewRateLimiter limiterY = new SlewRateLimiter(SwerveConstants.SLEW_RATE_LIMIT_PER_SECOND);
      while (true) {
        double xFraction = limiterX.calculate(x.get().in(Value));
        double yFraction = limiterY.calculate(y.get().in(Value));
        if (
          x.get().in(Percent) == 0 &&
          y.get().in(Percent) == 0 &&
          rotation.get().in(Percent) == 0
        ) {
          stopMotors();
        } else {
          driveFieldRelative(
            SwerveConstants.MAX_SPEED.times(SwerveConstants.AXIS_MAX_SPEED).times(yFraction),
            SwerveConstants.MAX_SPEED.times(SwerveConstants.AXIS_MAX_SPEED).times(xFraction),
            SwerveConstants.MAX_ANGULAR_RATE
              .times(SwerveConstants.AXIS_MAX_ANGULAR_RATE)
              .times(rotation.get())
          );
        }
        coro.yield();
      }
    })
      .withPriority(Command.LOWEST_PRIORITY)
      .named("Swerve: drive with joysticks");
  }

  /** Joystick translation while facing {@code targetAngle} (blue origin; flipped for red). */
  public Command driveFacingTarget(
    Supplier<Dimensionless> x,
    Supplier<Dimensionless> y,
    Supplier<Rotation2d> targetAngle
  ) {
    return run(coro -> {
      SlewRateLimiter limiterX = new SlewRateLimiter(SwerveConstants.SLEW_RATE_LIMIT_PER_SECOND);
      SlewRateLimiter limiterY = new SlewRateLimiter(SwerveConstants.SLEW_RATE_LIMIT_PER_SECOND);
      while (true) {
        double xFraction = limiterX.calculate(x.get().in(Value));
        double yFraction = limiterY.calculate(y.get().in(Value));
        driveAtAngle(
          SwerveConstants.MAX_SPEED.times(SwerveConstants.AXIS_MAX_SPEED).times(yFraction),
          SwerveConstants.MAX_SPEED.times(SwerveConstants.AXIS_MAX_SPEED).times(xFraction),
          targetAngle.get()
        );
        coro.yield();
      }
    }).named("Swerve: drive facing target");
  }

  public Command faceTarget(Supplier<Rotation2d> targetAngle) {
    return runRepeatedly(() ->
      driveAtAngle(MetersPerSecond.zero(), MetersPerSecond.zero(), targetAngle.get())
    ).named("Swerve: face target");
  }

  public Command crossWheels() {
    return run(coro -> {
      brakeX();
      coro.park();
    }).named("Swerve: cross wheels");
  }

  public Command stop() {
    return run(coro -> stopMotors()).named("Swerve: stop");
  }

  public Command driveAtVelocity(LinearVelocity x, LinearVelocity y, AngularVelocity rotation) {
    return run(coro -> {
      driveFieldRelative(x, y, rotation);
      while (true) {
        m_telemetry.log(
          "module0DriveRotationsPerSecond",
          getModule(0).getDriveMotor().getVelocity().getValue().in(RotationsPerSecond)
        );
        m_telemetry.log(
          "module0VelocityMetersPerSecond",
          getModule(0).getCurrentVelocity().velocity
        );
        coro.yield();
      }
    }).named("Swerve: drive at velocity");
  }

  /** Drives toward or away from the hub to {@code targetDistance} while facing it. */
  public Command driveToTuningDistance(
    Supplier<Distance> targetDistance,
    Supplier<Distance> currentDistance,
    Supplier<Rotation2d> targetAngle
  ) {
    return run(coro -> {
      PIDController pid = new PIDController(
        SwerveConstants.SHOOTER_TUNING_DRIVE_P,
        SwerveConstants.SHOOTER_TUNING_DRIVE_I,
        SwerveConstants.SHOOTER_TUNING_DRIVE_D
      );
      while (true) {
        Distance distance = currentDistance.get();
        Rotation2d target = targetAngle.get();
        LinearVelocity speed = MetersPerSecond.of(
          pid.calculate(distance.in(Inches), targetDistance.get().in(Inches))
        );
        m_telemetry.log("tuningDriveSpeedMetersPerSecond", speed.in(MetersPerSecond));
        if (
          !distance.isNear(
            targetDistance.get(),
            SwerveConstants.SHOOTER_TUNING_DISTANCE_TOLERANCE
          )
        ) {
          driveAtAngle(speed.times(target.getSin()), speed.times(-target.getCos()), target);
        } else {
          driveAtAngle(MetersPerSecond.zero(), MetersPerSecond.zero(), target);
        }
        coro.yield();
      }
    }).named("Swerve: drive to tuning distance");
  }

  // State-only commands don't require the drivetrain, so they never interrupt driving (plan U13).

  /** Waits for the DS and alliance, then zeroes field-centric and sets the operator perspective. */
  public Command initializeFromDriverStation() {
    return Command.noRequirements(coro -> {
      coro.waitUntil(() -> RobotState.isDSAttached() && MatchState.getAlliance().isPresent());
      seedFieldCentric();
      setOperatorForwardDirection(MatchInfo.alliance());
    }).named("Swerve: initialize from driver station");
  }

  public Command flipPerspective() {
    return Command.noRequirements(coro ->
      setOperatorForwardDirection(getOperatorForwardDirection().rotateBy(Rotation2d.PI))
    ).named("Swerve: flip perspective");
  }

  /** Makes the direction the robot is facing "forward" for field-centric driving. */
  public Command resetPerspective() {
    return Command.noRequirements(coro -> seedFieldCentric()).named("Swerve: reset perspective");
  }

  public Command useIntakeDriveModifiers() {
    return Command.noRequirements(coro ->
      setDriveModifiers(
        SwerveConstants.INTAKE_TRANSLATION_MODIFIER,
        SwerveConstants.INTAKE_ROTATION_MODIFIER
      )
    ).named("Swerve: use intake drive modifiers");
  }

  public Command useScoreDriveModifiers() {
    return Command.noRequirements(coro ->
      setDriveModifiers(
        SwerveConstants.SCORE_TRANSLATION_MODIFIER,
        SwerveConstants.SCORE_ROTATION_MODIFIER
      )
    ).named("Swerve: use score drive modifiers");
  }

  public Command usePassDriveModifiers() {
    return Command.noRequirements(coro ->
      setDriveModifiers(
        SwerveConstants.PASS_TRANSLATION_MODIFIER,
        SwerveConstants.PASS_ROTATION_MODIFIER
      )
    ).named("Swerve: use pass drive modifiers");
  }

  public Command resetDriveModifiers() {
    return Command.noRequirements(coro ->
      setDriveModifiers(Percent.of(100), Percent.of(100))
    ).named("Swerve: reset drive modifiers");
  }

  /** Drives 1 s forward, 1 s left, then spins for 1 s, for checking the drive in the pit. */
  public Command runDriveTest() {
    return run(coro -> {
      // TODO(v3-bug #8): robotbase never actually reset the perspective first, and nothing stops
      // the robot after the last step (it keeps spinning).
      coro.await(
        driveAtVelocity(MetersPerSecond.of(1), MetersPerSecond.zero(), RadiansPerSecond.zero())
          .withTimeout(Seconds.of(1))
      );
      coro.await(
        driveAtVelocity(MetersPerSecond.zero(), MetersPerSecond.of(1), RadiansPerSecond.zero())
          .withTimeout(Seconds.of(1))
      );
      coro.await(
        driveAtVelocity(MetersPerSecond.zero(), MetersPerSecond.zero(), RadiansPerSecond.of(2))
          .withTimeout(Seconds.of(1))
      );
    }).named("Swerve: run drive test");
  }
}
