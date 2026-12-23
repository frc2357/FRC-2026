package first.robot.mechanisms.launcher.shooter;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import first.robot.util.SimBattery;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

public class ShooterSim {

  private final FlywheelSim m_flywheelSim;
  private final TalonFXSimState m_leaderMotorSim;
  private final TalonFXSimState m_followerMotorSim;

  public ShooterSim(TalonFX leaderMotor, TalonFX followerMotor) {
    m_flywheelSim = new FlywheelSim(
      Models.flywheelFromPhysicalConstants(
        ShooterConstants.GEARBOX,
        ShooterConstants.MOI.baseUnitMagnitude(),
        ShooterConstants.GEARING.getMechanismToRotorRatio()
      ),
      ShooterConstants.GEARBOX
    );

    m_leaderMotorSim = leaderMotor.getSimState();
    m_followerMotorSim = followerMotor.getSimState();

    SimBattery.addLoad(this::getCurrentDrawAmps);
  }

  public void update() {
    m_leaderMotorSim.setSupplyVoltage(RoboRioSim.getVInVoltage());
    m_followerMotorSim.setSupplyVoltage(RoboRioSim.getVInVoltage());

    // The flywheel model already represents both motors, so it takes one motor's voltage.
    m_flywheelSim.setInputVoltage(m_leaderMotorSim.getMotorVoltage());
    m_flywheelSim.update(0.02);

    double rotorRotationsPerSecond =
      getVelocity().in(RotationsPerSecond) *
      ShooterConstants.GEARING.getMechanismToRotorRatio();

    m_leaderMotorSim.setRotorVelocity(rotorRotationsPerSecond);
    m_leaderMotorSim.addRotorPosition(rotorRotationsPerSecond * 0.02);
    m_followerMotorSim.setRotorVelocity(rotorRotationsPerSecond);
    m_followerMotorSim.addRotorPosition(rotorRotationsPerSecond * 0.02);
  }

  public AngularVelocity getVelocity() {
    return RadiansPerSecond.of(m_flywheelSim.getAngularVelocity());
  }

  public LinearVelocity getExitVelocity() {
    return MetersPerSecond.ofBaseUnits(
      (getVelocity().baseUnitMagnitude() *
          ShooterConstants.DIAMETER.div(2).baseUnitMagnitude()) *
        ShooterConstants.SIM_SPEED_TRANSFER_FACTOR
    );
  }

  public double getCurrentDrawAmps() {
    return m_flywheelSim.getCurrentDraw();
  }
}
