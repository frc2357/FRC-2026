package first.robot.mechanisms.intake.intakerunner;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import first.robot.util.SimBattery;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.units.measure.AngularVelocity;

public class IntakeRunnerSim {

  private final FlywheelSim m_flywheelSim;
  private final TalonFXSimState m_leaderMotorSim;
  private final TalonFXSimState m_followerMotorSim;

  public IntakeRunnerSim(TalonFX leaderMotor, TalonFX followerMotor) {
    m_flywheelSim = new FlywheelSim(
      Models.flywheelFromPhysicalConstants(
        IntakeRunnerConstants.GEARBOX,
        IntakeRunnerConstants.MOI.baseUnitMagnitude(),
        IntakeRunnerConstants.GEARING.getMechanismToRotorRatio()
      ),
      IntakeRunnerConstants.GEARBOX
    );

    m_leaderMotorSim = leaderMotor.getSimState();
    m_followerMotorSim = followerMotor.getSimState();

    SimBattery.addLoad(this::getCurrentDrawAmps);
  }

  public void update() {
    m_leaderMotorSim.setSupplyVoltage(RoboRioSim.getVInVoltage());
    m_followerMotorSim.setSupplyVoltage(RoboRioSim.getVInVoltage());

    m_flywheelSim.setInputVoltage(
      m_leaderMotorSim.getMotorVoltage() + m_followerMotorSim.getMotorVoltage()
    );
    m_flywheelSim.update(0.02);

    double rotorRotationsPerSecond =
      getVelocity().in(RotationsPerSecond) *
      IntakeRunnerConstants.GEARING.getMechanismToRotorRatio();

    m_leaderMotorSim.setRotorVelocity(rotorRotationsPerSecond);
    m_leaderMotorSim.addRotorPosition(rotorRotationsPerSecond * 0.02);
    m_followerMotorSim.setRotorVelocity(rotorRotationsPerSecond);
    m_followerMotorSim.addRotorPosition(rotorRotationsPerSecond * 0.02);
  }

  public AngularVelocity getVelocity() {
    return RadiansPerSecond.of(m_flywheelSim.getAngularVelocity());
  }

  public double getCurrentDrawAmps() {
    return m_flywheelSim.getCurrentDraw();
  }
}
