package first.robot.mechanisms.indexer;

import first.robot.mechanisms.indexer.feeder.Feeder;
import first.robot.mechanisms.indexer.feeder.FeederConstants;
import first.robot.mechanisms.indexer.floor.Floor;
import first.robot.mechanisms.indexer.floor.FloorConstants;
import first.robot.mechanisms.indexer.kicker.Kicker;
import first.robot.mechanisms.indexer.kicker.KickerConstants;
import first.robot.mechanisms.indexer.tunnel.Tunnel;
import first.robot.mechanisms.indexer.tunnel.TunnelConstants;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.units.measure.Dimensionless;

@Logged
public class Indexer implements Mechanism {

  public final Floor floor = new Floor();
  public final Tunnel tunnel = new Tunnel();
  public final Feeder feeder = new Feeder();
  public final Kicker kicker = new Kicker();

  private boolean m_isFeeding = false;

  public boolean isFeeding() {
    return m_isFeeding;
  }

  public Command feed() {
    return run(coro ->
      coro.awaitAll(
        feeder.setVelocity(() -> FeederConstants.FEED_SPEED),
        kicker.setSpeed(() -> KickerConstants.KICK_SPEED),
        tunnel.setSpeed(() -> TunnelConstants.TUNNEL_SPEED),
        floor.setSpeed(() -> FloorConstants.FLOOR_SPEED)
      )
    ).named("Indexer: feed");
  }

  /** Feeds while {@code condition} is true and stops all four stages while it is false. */
  public Command feedWhile(BooleanSupplier condition) {
    return run(coro -> {
      while (true) {
        m_isFeeding = false;
        coro.waitUntil(condition);
        m_isFeeding = true;
        coro.await(feed().until(() -> !condition.getAsBoolean()).named("Indexer: feed until false"));
      }
    })
      .whenExited(() -> m_isFeeding = false)
      .named("Indexer: feed while");
  }

  /** Runs all four stages slowly to clear stuck fuel. */
  public Command clean() {
    return run(coro ->
      coro.awaitAll(
        feeder.setSpeed(() -> FeederConstants.SLOW_FEED_SPEED),
        tunnel.setSpeed(() -> TunnelConstants.SLOW_TUNNEL_SPEED),
        floor.setSpeed(() -> FloorConstants.SLOW_FLOOR_SPEED),
        kicker.setSpeed(() -> KickerConstants.CLEAN_SPEED)
      )
    ).named("Indexer: clean");
  }

  public Command setFloorAndKickerSpeedFromAxis(Supplier<Dimensionless> axis) {
    return run(coro ->
      coro.awaitAll(floor.setSpeedFromAxis(axis), kicker.setSpeedFromAxis(axis))
    ).named("Indexer: set floor and kicker speed from axis");
  }

  public Command stop() {
    return run(coro ->
      coro.awaitAll(floor.stop(), tunnel.stop(), feeder.stop(), kicker.stop())
    ).named("Indexer: stop");
  }

  /** Commands can't run while disabled, so Robot.disabledInit calls this directly. */
  public void stopMotors() {
    floor.stopMotor();
    tunnel.stopMotor();
    feeder.stopMotor();
    kicker.stopMotor();
  }
}
