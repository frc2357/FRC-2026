package first.robot.mechanisms.launcher;

import first.robot.mechanisms.launcher.hood.Hood;
import first.robot.mechanisms.launcher.shooter.Shooter;
import first.robot.mechanisms.launcher.shooter.ShooterConstants;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

@Logged
public class Launcher implements Mechanism {

  public final Shooter shooter = new Shooter();
  public final Hood hood = new Hood();

  // Read every loop by the default commands. A setDefaultCommand made inside a toggle command
  // would revert when that command ended, so the toggles flip these flags instead (plan U9).
  private boolean m_autoHomeEnabled = true;
  private boolean m_idleEnabled = true;

  /** Call from an opmode constructor so the defaults are scoped to that opmode (plan §2). */
  public void setDefaultCommands() {
    hood.setDefaultCommand(holdHoodHomeWhileEnabled());
    shooter.setDefaultCommand(idleShooterWhileEnabled());
  }

  private Command holdHoodHomeWhileEnabled() {
    return hood
      .run(coro -> {
        while (true) {
          coro.waitUntil(() -> m_autoHomeEnabled);
          coro.await(
            hood.home().until(() -> !m_autoHomeEnabled).named("Hood: home while enabled")
          );
          hood.stopMotor();
        }
      })
      .withPriority(Command.LOWEST_PRIORITY)
      .named("Hood: default");
  }

  private Command idleShooterWhileEnabled() {
    return shooter
      .run(coro -> {
        while (true) {
          coro.waitUntil(() -> m_idleEnabled);
          coro.await(
            shooter
              .setVelocity(() -> ShooterConstants.Setpoints.IDLE_SPEED)
              .until(() -> !m_idleEnabled)
              .named("Shooter: idle while enabled")
          );
        }
      })
      .withPriority(Command.LOWEST_PRIORITY)
      .named("Shooter: default");
  }

  public Command toggleAutoHome() {
    return Command.noRequirements(coro -> m_autoHomeEnabled = !m_autoHomeEnabled).named(
      "Launcher: toggle auto home"
    );
  }

  public Command toggleIdle() {
    return Command.noRequirements(coro -> m_idleEnabled = !m_idleEnabled).named(
      "Launcher: toggle idle"
    );
  }

  public Command aim(Supplier<AngularVelocity> velocity, Supplier<Angle> angle) {
    return run(coro ->
      coro.awaitAll(shooter.setVelocity(velocity), hood.setAngle(angle))
    ).named("Launcher: aim");
  }

  public Command stop() {
    return run(coro -> coro.awaitAll(shooter.stop(), hood.stop())).named("Launcher: stop");
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopMotors() {
    shooter.stopMotor();
    hood.stopMotor();
  }
}
