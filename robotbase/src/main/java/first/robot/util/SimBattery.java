package first.robot.util;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.RoboRioSim;

/**
 * Simulated battery shared by all mechanism sims.
 *
 * <p>Each sim registers its current draw with {@link #addLoad}. {@link #update} is called once per
 * loop from {@code Robot.simulationPeriodic()} (after every sim has updated) and sets the battery
 * voltage from the total load, so no single sim overwrites it with only its own current.
 */
public final class SimBattery {

  private static final List<DoubleSupplier> s_loads = new ArrayList<>();

  /** Registers a current draw (amps) to include in the battery load. */
  public static void addLoad(DoubleSupplier currentAmps) {
    s_loads.add(currentAmps);
  }

  /** Sets the simulated battery voltage from the total current of all registered loads. */
  public static void update() {
    double[] currents = new double[s_loads.size()];
    for (int i = 0; i < currents.length; i++) {
      // Sims report negative current when running in reverse; the battery load is the same.
      currents[i] = Math.abs(s_loads.get(i).getAsDouble());
    }
    RoboRioSim.setVInVoltage(
      BatterySim.calculateDefaultBatteryLoadedVoltage(currents)
    );
  }
}
