package first.robot.mechanisms.intake;

import first.robot.mechanisms.intake.intakepivot.IntakePivot;
import first.robot.mechanisms.intake.intakepivot.IntakePivotConstants;
import first.robot.mechanisms.intake.intakerunner.IntakeRunner;
import first.robot.mechanisms.intake.intakerunner.IntakeRunnerConstants;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.units.measure.Dimensionless;

@Logged
public class Intake implements Mechanism {

  public final IntakePivot pivot = new IntakePivot();
  public final IntakeRunner runner = new IntakeRunner();

  /**
   * Drives the pivot until {@code done}. Yields once before checking: coro.waitUntil checks
   * immediately, but robotbase first checked a new command's end condition on the next loop, so
   * stall detection never saw the current from the previous direction.
   */
  private void drivePivotUntil(Coroutine coro, Dimensionless speed, BooleanSupplier done) {
    coro.fork(pivot.setSpeed(() -> speed));
    coro.yield();
    coro.waitUntil(done);
  }

  private void deployAndRunRollers(Coroutine coro) {
    coro.fork(runner.setSpeed(() -> IntakeRunnerConstants.TELEOP_INTAKING_SPEED));
    drivePivotUntil(coro, IntakePivotConstants.DEPLOY_SPEED, pivot::isIntakeCurrentStalling);
    coro.fork(pivot.setSpeed(() -> IntakePivotConstants.HOLD_DOWN_SPEED));
    coro.park();
  }

  public Command deploy() {
    return run(coro ->
      drivePivotUntil(coro, IntakePivotConstants.DEPLOY_SPEED, pivot::isIntakeCurrentStalling)
    ).named("Intake: deploy");
  }

  public Command retract() {
    return run(coro ->
      drivePivotUntil(coro, IntakePivotConstants.RETRACT_SPEED, pivot::isIntakeCurrentStalling)
    ).named("Intake: retract");
  }

  /**
   * Zeroes the pivot encoder (so the pivot must start retracted), then deploys fast until deployed
   * and stalling, giving up after INTAKE_MAXIMUM_STALL_TIME.
   */
  public Command autoDeploy() {
    return run(coro -> {
      coro.await(pivot.zeroEncoder());
      coro.fork(pivot.setSpeed(() -> IntakePivotConstants.GO_DOWN_REAL_FAST));
      coro.yield();
      coro.waitUntil(
        () -> pivot.isInDeployedPosition() && pivot.isIntakeCurrentStalling(),
        IntakePivotConstants.INTAKE_MAXIMUM_STALL_TIME
      );
    }).named("Intake: auto deploy");
  }

  /** Runs the rollers slowly and bounces the pivot to shake fuel into the indexer. */
  public Command jiggle() {
    return run(coro -> {
      coro.fork(runner.setSpeed(() -> IntakeRunnerConstants.INTAKE_JIGGLING_SPEED));
      while (true) {
        // drivePivotUntil, inlined so the loop visibly yields (WPILib compile check).
        coro.fork(pivot.setSpeed(() -> IntakePivotConstants.JIGGLE_UP_SPEED));
        coro.yield();
        coro.waitUntil(
          () ->
            pivot.isIntakeCurrentStalling() ||
            pivot.isAbovePosition(IntakePivotConstants.INTAKE_JIGGLE_UP_ENCODER_ROTATIONS)
        );

        coro.fork(pivot.setSpeed(() -> IntakePivotConstants.JIGGLE_DOWN_SPEED));
        coro.yield();
        coro.waitUntil(pivot::isIntakeCurrentStalling);
      }
    }).named("Intake: jiggle");
  }

  /** Repeatedly raises the pivot (until stall or PIT_UP_TIME) and lowers it, for pit testing. */
  public Command cycleForPit() {
    return run(coro -> {
      while (true) {
        coro.fork(pivot.setSpeed(() -> IntakePivotConstants.PIT_UP_SPEED));
        coro.yield();
        coro.waitUntil(pivot::isIntakeCurrentStalling, IntakePivotConstants.PIT_UP_TIME);

        coro.fork(pivot.setSpeed(() -> IntakePivotConstants.JIGGLE_DOWN_SPEED));
        coro.yield();
        coro.waitUntil(pivot::isIntakeCurrentStalling);
      }
    }).named("Intake: cycle for pit");
  }

  /** Deploys, holds the pivot down and runs the rollers until canceled. */
  public Command intake() {
    return run(this::deployAndRunRollers).named("Intake: intake");
  }

  public Command intakeUntil(BooleanSupplier until) {
    return run(this::deployAndRunRollers).until(until).named("Intake: intake until");
  }

  public Command stop() {
    return run(coro -> coro.awaitAll(pivot.stop(), runner.stop())).named("Intake: stop");
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopMotors() {
    pivot.stopMotor();
    runner.stopMotor();
  }
}
