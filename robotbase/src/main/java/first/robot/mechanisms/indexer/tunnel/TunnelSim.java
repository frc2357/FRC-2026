package first.robot.mechanisms.indexer.tunnel;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import first.robot.util.SimBattery;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.units.measure.AngularVelocity;

public class TunnelSim {

  private final FlywheelSim m_flywheelSim;
  private final SparkMaxSim m_motorSim;

  public TunnelSim(SparkMax motor) {
    m_flywheelSim = new FlywheelSim(
      Models.flywheelFromPhysicalConstants(
        TunnelConstants.GEARBOX,
        TunnelConstants.MOI.baseUnitMagnitude(),
        TunnelConstants.GEARING.getMechanismToRotorRatio()
      ),
      TunnelConstants.GEARBOX
    );

    m_motorSim = new SparkMaxSim(motor, TunnelConstants.GEARBOX);

    SimBattery.addLoad(this::getCurrentDrawAmps);
  }

  public void update() {
    m_flywheelSim.setInput(
      m_motorSim.getAppliedOutput() * RoboRioSim.getVInVoltage()
    );

    m_flywheelSim.update(0.02);

    m_motorSim.iterate(
      getVelocity().in(RPM) * TunnelConstants.GEARING.getMechanismToRotorRatio(),
      RoboRioSim.getVInVoltage(),
      0.02
    );
  }

  public AngularVelocity getVelocity() {
    return RadiansPerSecond.of(m_flywheelSim.getAngularVelocity());
  }

  public double getCurrentDrawAmps() {
    return m_flywheelSim.getCurrentDraw();
  }
}
