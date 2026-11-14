package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RPM;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.BatterySim;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import frc.robot.Constants.HOOD;
import frc.robot.Constants.SHOOTER;
import frc.robot.Robot;

public class ShooterSim {

  private final Timer m_shootTimer = new Timer();

  private final FlywheelSim m_flywheelSim;
  private final SparkMaxSim m_leaderMotorSim;
  private final SparkMaxSim m_followerMotorSim;

  public ShooterSim(SparkMax leaderMotor, SparkMax followerMotor) {
    m_flywheelSim = new FlywheelSim(
      LinearSystemId.createFlywheelSystem(
        SHOOTER.GEARBOX,
        SHOOTER.MOI.baseUnitMagnitude(),
        SHOOTER.GEARING.getMechanismToRotorRatio()
      ),
      SHOOTER.GEARBOX
    );

    m_leaderMotorSim = new SparkMaxSim(leaderMotor, DCMotor.getNEO(1));
    m_followerMotorSim = new SparkMaxSim(followerMotor, DCMotor.getNEO(1));

    m_shootTimer.start();
  }

  public void update() {
    m_flywheelSim.setInput(
      m_leaderMotorSim.getAppliedOutput() * RoboRioSim.getVInVoltage() +
        m_followerMotorSim.getAppliedOutput() * RoboRioSim.getVInVoltage()
    );

    m_flywheelSim.update(0.02);

    m_leaderMotorSim.iterate(
      m_flywheelSim.getAngularVelocityRPM() *
        SHOOTER.GEARING.getMechanismToRotorRatio(),
      RoboRioSim.getVInVoltage(),
      0.02
    );

    m_followerMotorSim.iterate(
      m_flywheelSim.getAngularVelocityRPM() *
        SHOOTER.GEARING.getMechanismToRotorRatio(),
      RoboRioSim.getVInVoltage(),
      0.02
    );

    RoboRioSim.setVInVoltage(
      BatterySim.calculateDefaultBatteryLoadedVoltage(getCurrentDrawAmps())
    );

    if (
      DriverStation.isEnabled() &&
      Robot.driverControls.isShooting.getAsBoolean() &&
      m_shootTimer.hasElapsed(SHOOTER.SIM_TIME_BETWEEN_SHOT) &&
      // using initial target velocity instead of continuous target velocity because simulation doesn't account for RPM drop when shooting
      Robot.shooter.isAtInitialTargetVelocity()
    ) {
      launchFuel();
      m_shootTimer.reset();
    }
  }

  private void launchFuel() {
    if (Robot.simFuelStored == 0) return;
    Robot.simFuelStored--;

    Robot.fuelSim.launchFuel(
      getExitVelocity(),
      Degrees.of(90)
        .minus(Robot.hood.getAngle())
        .minus(HOOD.SIM_EXIT_ANGLE_OFFSET),
      Degrees.zero(),
      SHOOTER.ROBOT_TO_SHOOTER_HEIGHT
    );
  }

  public double getVelocityRPM() {
    return m_flywheelSim.getAngularVelocityRPM();
  }

  public LinearVelocity getExitVelocity() {
    return MetersPerSecond.ofBaseUnits(
      (RPM.of(getVelocityRPM()).baseUnitMagnitude() *
          SHOOTER.DIAMETER.div(2).baseUnitMagnitude()) *
        SHOOTER.SIM_SPEED_TRANSFER_FACTOR
    );
  }

  public double getCurrentDrawAmps() {
    return m_flywheelSim.getCurrentDrawAmps();
  }
}
