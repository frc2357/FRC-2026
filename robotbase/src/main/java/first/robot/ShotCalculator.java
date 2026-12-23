package first.robot;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;

import first.robot.ShiftTimer.ShiftInfo;
import first.robot.constants.FieldLocations;
import first.robot.mechanisms.launcher.shooter.ShooterConstants;
import first.robot.mechanisms.swerve.Swerve;
import first.robot.util.AllianceFlipUtil;
import first.robot.util.MathUtil;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.shape.Rectangle2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

/**
 * Computes the shooter velocity, hood angle and drive angle to hit the hub (or a passing point)
 * while moving. Call {@link #update()} once per loop before the scheduler runs.
 */
public class ShotCalculator {

  public record CalculatedShot(
    AngularVelocity shooterVelocity,
    Angle hoodPosition,
    Rotation2d driveAngle,
    Time timeOfFlight
  ) {}

  private final Swerve m_swerve;
  private final ShooterCurveManager m_curves;
  private final ShiftTimer m_shiftTimer;

  private final TelemetryTable m_telemetry = Telemetry.getTable("ShotCalculator");
  private final Field2d m_targetField = new Field2d();

  private Distance m_shooterToTargetDistance = Meters.of(0);
  private CalculatedShot m_latestCalculatedShot = new CalculatedShot(
    RotationsPerSecond.of(0),
    Degrees.of(0),
    Rotation2d.fromDegrees(0),
    Seconds.of(0)
  );
  private boolean m_isFireControlApproved = true;

  public ShotCalculator(Swerve swerve, ShooterCurveManager curves, ShiftTimer shiftTimer) {
    m_swerve = swerve;
    m_curves = curves;
    m_shiftTimer = shiftTimer;
  }

  public void update() {
    m_latestCalculatedShot = calculateShotOnTheFly();
    m_isFireControlApproved = calculateFireControlApproval();

    m_telemetry.log("isInAllianceZone", isInAllianceZone());
    m_telemetry.log("isFireControlApproved", m_isFireControlApproved);
    m_telemetry.log("isPositionedToShoot", isPositionedToShoot());
  }

  /** Lookup-table shoot on the fly: aims at where the shooter will be when the fuel arrives. */
  private CalculatedShot calculateShotOnTheFly() {
    Pose2d initialRobotPose = m_swerve.getFieldRelativePose2d();
    ChassisVelocities robotRelativeSpeeds = m_swerve.getCurrentRobotRelativeSpeeds();
    ChassisVelocities fieldRelativeSpeeds = m_swerve.getCurrentFieldRelativeSpeeds();

    // Predict where the robot actually is after the latency.
    double latencySeconds = ScoringConstants.SOTF_LATENCY_COMPENSATION.in(Seconds);
    Pose2d velocityCompensatedRobotPose = initialRobotPose.plus(
      new Twist2d(
        robotRelativeSpeeds.vx * latencySeconds,
        robotRelativeSpeeds.vy * latencySeconds,
        robotRelativeSpeeds.omega * latencySeconds
      ).exp()
    );

    Pose2d shooterPose = velocityCompensatedRobotPose.transformBy(
      ShooterConstants.ROBOT_TO_SHOOTER
    );

    Translation2d target = AllianceFlipUtil.apply(getShotTarget());

    m_shooterToTargetDistance = Meters.of(target.getDistance(shooterPose.getTranslation()));
    m_telemetry.log("directDistanceInches", m_shooterToTargetDistance.in(Inches));

    ChassisVelocities shooterSpeeds = MathUtil.transformVelocity(
      fieldRelativeSpeeds,
      ShooterConstants.ROBOT_TO_SHOOTER.getTranslation(),
      initialRobotPose.getRotation()
    );

    // The time of flight depends on the distance, which depends on where the shooter will be
    // after that time of flight, so iterate until it converges. More iterations are more
    // accurate but slower; a few are enough.
    Time timeOfFlight = m_curves.getTimeOfFlight(m_shooterToTargetDistance);
    Pose2d futureShooterPose = shooterPose;
    Distance futureShooterToTargetDistance = m_shooterToTargetDistance;
    for (int i = 0; i < ScoringConstants.SOTF_CONVERGE_ITERATIONS; i++) {
      timeOfFlight = m_curves.getTimeOfFlight(futureShooterToTargetDistance);
      double offsetXMeters = shooterSpeeds.vx * timeOfFlight.in(Seconds);
      double offsetYMeters = shooterSpeeds.vy * timeOfFlight.in(Seconds);
      futureShooterPose = new Pose2d(
        shooterPose.getTranslation().plus(new Translation2d(offsetXMeters, offsetYMeters)),
        shooterPose.getRotation()
      );
      futureShooterToTargetDistance = Meters.of(
        target.getDistance(futureShooterPose.getTranslation())
      );
    }

    AngularVelocity shooterVelocity;
    Angle hoodAngle;
    if (isInAllianceZone()) {
      shooterVelocity = m_curves.getScoringShooterVelocity(futureShooterToTargetDistance);
      hoodAngle = m_curves.getScoringHoodAngle(futureShooterToTargetDistance);
    } else {
      shooterVelocity = m_curves.getPassingShooterVelocity(futureShooterToTargetDistance);
      hoodAngle = m_curves.getPassingHoodAngle(futureShooterToTargetDistance);
    }

    Pose2d futureRobotPose = futureShooterPose.transformBy(
      ShooterConstants.ROBOT_TO_SHOOTER.inverse()
    );
    Rotation2d driveAngle = computeTargetDriveAngle(futureRobotPose, target);

    m_targetField.setRobotPose(target.getX(), target.getY(), Rotation2d.fromDegrees(0));
    m_telemetry.log("targetField", m_targetField);
    m_telemetry.log("targetDriveAngleDegrees", driveAngle.getDegrees());
    m_telemetry.log(
      "targetShooterVelocityRotationsPerSecond",
      shooterVelocity.in(RotationsPerSecond)
    );

    return new CalculatedShot(shooterVelocity, hoodAngle, driveAngle, timeOfFlight);
  }

  /**
   * The shooter is off-center, so pointing the robot center at the target misses. Each iteration
   * finds where the shooter would be when facing the current guess and re-aims from there.
   */
  private static Rotation2d computeTargetDriveAngle(Pose2d robotPose, Translation2d target) {
    // getAngle() is empty for a zero-length vector (robot exactly on the target); 2026 gave 0.
    Rotation2d driveAngleGuess = target
      .minus(robotPose.getTranslation())
      .getAngle()
      .orElse(Rotation2d.ZERO);

    for (int i = 0; i < ScoringConstants.DRIVE_ANGLE_CONVERGE_ITERATIONS; i++) {
      Translation2d projectedShooterPosition = robotPose
        .getTranslation()
        .plus(ShooterConstants.ROBOT_TO_SHOOTER.getTranslation().rotateBy(driveAngleGuess));

      Rotation2d shooterToTargetAngle = target
        .minus(projectedShooterPosition)
        .getAngle()
        .orElse(Rotation2d.ZERO);

      // The shooter is mounted at an angle, so take its mount angle back out.
      driveAngleGuess = shooterToTargetAngle.minus(ShooterConstants.ROBOT_TO_SHOOTER.getRotation());
    }

    return driveAngleGuess;
  }

  /**
   * Approves feeding unless we're scoring at an inactive hub. Feeding starts early if the hub
   * activates before the fuel would arrive.
   */
  private boolean calculateFireControlApproval() {
    if (!RobotState.isFMSAttached()) {
      return true;
    }
    if (!isInAllianceZone()) {
      return true; // passing is always allowed
    }

    ShiftInfo shiftInfo = m_shiftTimer.getShiftInfo();
    if (shiftInfo.isHubActive()) {
      return true;
    }

    return shiftInfo
      .timeRemaining()
      .lte(m_latestCalculatedShot.timeOfFlight().plus(ScoringConstants.PREFIRE_FEED_LATENCY));
  }

  private Translation2d getShotTarget() {
    Pose2d shooterPose = m_swerve
      .getAllianceRelativePose2d()
      .transformBy(ShooterConstants.ROBOT_TO_SHOOTER);

    if (isInAllianceZone()) {
      return FieldLocations.Hub.CENTER_POINT;
    } else if (shooterPose.getY() > FieldLocations.Hub.CENTER_POINT.getY()) {
      return FieldLocations.LEFT_PASSING_POINT;
    } else {
      return FieldLocations.RIGHT_PASSING_POINT;
    }
  }

  public boolean isInAllianceZone() {
    Pose2d shooterPose = m_swerve
      .getAllianceRelativePose2d()
      .transformBy(ShooterConstants.ROBOT_TO_SHOOTER);
    return shooterPose.getX() < FieldLocations.LinesVertical.SCORE_ZONE_METERS;
  }

  /** False while the shooter is inside a no-shoot zone. */
  public boolean isPositionedToShoot() {
    Pose2d shooterPose = m_swerve
      .getFieldRelativePose2d()
      .transformBy(ShooterConstants.ROBOT_TO_SHOOTER);
    for (Rectangle2d zone : ScoringConstants.NO_SHOOT_ZONES) {
      if (zone.contains(shooterPose.getTranslation())) {
        return false;
      }
    }
    return true;
  }

  /** Computed in {@link #update()}. */
  public boolean isFireControlApproved() {
    return m_isFireControlApproved;
  }

  public Distance getDistance() {
    return m_shooterToTargetDistance;
  }

  public CalculatedShot getCalculatedShot() {
    return m_latestCalculatedShot;
  }

  public Rotation2d getCalculatedDriveAngle() {
    return m_latestCalculatedShot.driveAngle();
  }

  public AngularVelocity getCalculatedShooterVelocity() {
    return m_latestCalculatedShot.shooterVelocity();
  }

  public Angle getCalculatedHoodAngle() {
    return m_latestCalculatedShot.hoodPosition();
  }
}
