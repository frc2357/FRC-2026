package first.robot.mechanisms;

import first.robot.ShotCalculator;
import first.robot.mechanisms.indexer.Indexer;
import first.robot.mechanisms.intake.Intake;
import first.robot.mechanisms.intake.intakerunner.IntakeRunnerConstants;
import first.robot.mechanisms.launcher.Launcher;
import first.robot.mechanisms.launcher.hood.HoodConstants;
import first.robot.mechanisms.launcher.shooter.ShooterConstants;
import first.robot.mechanisms.swerve.Swerve;
import first.robot.mechanisms.swerve.TunerConstants;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.epilogue.Logged;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Dimensionless;

/** The one top-level mechanism. It creates every other mechanism, drivetrain included. */
@Logged
public class SuperMechanism implements Mechanism {

  public final Swerve swerve = TunerConstants.createDrivetrain();
  public final Intake intake = new Intake();
  public final Indexer indexer = new Indexer();
  public final Launcher launcher = new Launcher();

  /** Aims, waits until the shooter is at speed, then feeds until canceled. */
  public Command score(Supplier<AngularVelocity> velocity, Supplier<Angle> angle) {
    return score(velocity, angle, "score");
  }

  private Command score(
    Supplier<AngularVelocity> velocity,
    Supplier<Angle> angle,
    String action
  ) {
    return run(coro -> {
      coro.fork(launcher.aim(velocity, angle));
      coro.waitUntil(launcher.shooter.isAtContinuousTargetVelocityTrigger());
      coro.await(indexer.feed());
    }).named("Super Mechanism: " + action);
  }

  public Command shoot(Supplier<AngularVelocity> velocity, Supplier<Angle> angle) {
    return run(coro -> coro.awaitAll(score(velocity, angle), intake.jiggle())).named(
      "Super Mechanism: shoot"
    );
  }

  public Command scoreHub() {
    return score(
      () -> ShooterConstants.Setpoints.HUB_SHOT,
      () -> HoodConstants.Setpoints.HUB_SHOT,
      "score hub"
    );
  }

  public Command scoreTrench() {
    return score(
      () -> ShooterConstants.Setpoints.TRENCH_SHOT,
      () -> HoodConstants.Setpoints.TRENCH_SHOT,
      "score trench"
    );
  }

  public Command scoreTower() {
    return score(
      () -> ShooterConstants.Setpoints.TOWER_SHOT,
      () -> HoodConstants.Setpoints.TOWER_SHOT,
      "score tower"
    );
  }

  public Command scoreOutpost() {
    return score(
      () -> ShooterConstants.Setpoints.OUTPOST_SHOT,
      () -> HoodConstants.Setpoints.OUTPOST_SHOT,
      "score outpost"
    );
  }

  public Command shootSlowlyForPit() {
    return score(
      () -> ShooterConstants.Setpoints.PIT_SHOT,
      () -> HoodConstants.Setpoints.PIT_SHOT,
      "shoot slowly for pit"
    );
  }

  /**
   * Aims at the calculated shot and faces the target while the driver translates. Starts feeding
   * once the shooter first reaches speed (or we're passing, or {@code button} is pressed again),
   * then feeds while positioned, at speed and approved by fire control, or while it's held.
   */
  public Command teleopScore(
    ShotCalculator shot,
    Supplier<Dimensionless> x,
    Supplier<Dimensionless> y,
    BooleanSupplier button
  ) {
    return run(coro -> {
      coro.fork(launcher.aim(shot::getCalculatedShooterVelocity, shot::getCalculatedHoodAngle));
      coro.fork(swerve.driveFacingTarget(x, y, shot::getCalculatedDriveAngle));

      // Created here so their debounce windows start now (see Shooter).
      Trigger atInitialVelocity = launcher.shooter.isAtInitialTargetVelocityTrigger();
      Trigger atContinuousVelocity = launcher.shooter.isAtContinuousTargetVelocityTrigger();

      coro.awaitAny(
        Command.waitUntil(atInitialVelocity).named("Super Mechanism: wait for shooter speed"),
        Command.parallel(
          // TODO(v3-bug #6): waits for the match time to pass 0.5 s, not for 0.5 s to elapse.
          Command.waitUntil(() -> Timer.getMatchTime() > 0.5).named(
            "Super Mechanism: wait for match time"
          ),
          Command.waitUntil(() -> !shot.isInAllianceZone()).named(
            "Super Mechanism: wait to leave alliance zone"
          )
        ).named("Super Mechanism: wait to pass"),
        Command.noRequirements(c -> {
          // A fresh press: release first, so the press that started scoring doesn't count.
          c.waitUntil(() -> !button.getAsBoolean());
          c.waitUntil(button);
        }).named("Super Mechanism: wait for button press")
      );

      coro.await(
        indexer.feedWhile(() ->
          (shot.isPositionedToShoot() &&
            atContinuousVelocity.getAsBoolean() &&
            shot.isFireControlApproved()) ||
          button.getAsBoolean()
        )
      );
    }).named("Super Mechanism: teleop score");
  }

  /** Runs the indexer, intake rollers and shooter slowly to clear stuck fuel. */
  public Command clean() {
    return run(coro ->
      coro.awaitAll(
        indexer.clean(),
        intake.runner.setSpeed(() -> IntakeRunnerConstants.CLEAN_SPEED),
        launcher.shooter.setSpeed(() -> ShooterConstants.CLEAN_SPEED)
      )
    ).named("Super Mechanism: clean");
  }

  /**
   * Stops the intake, indexer and launcher and interrupts their commands; their default commands
   * resume afterwards. Leaves the drivetrain alone, as robotbase did.
   */
  public Command stopAll() {
    return run(coro -> coro.awaitAll(intake.stop(), indexer.stop(), launcher.stop())).named(
      "Super Mechanism: stop all"
    );
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopAllMotors() {
    swerve.stopMotors();
    intake.stopMotors();
    indexer.stopMotors();
    launcher.stopMotors();
  }
}
