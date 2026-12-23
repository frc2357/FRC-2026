package first.robot.mechanisms.intake.intakepivot;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import first.robot.util.SimBattery;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.units.measure.Angle;

public class IntakePivotSim {

  private final SingleJointedArmSim m_armSim;
  private final TalonFXSimState m_motorSim;

  private Pose3d m_currentIntakePivotPose = new Pose3d(
    IntakePivotConstants.SIMULATION_STATIC_OFFSET_TRANSLATION,
    Rotation3d.ZERO
  );
  private Pose3d m_currentHopperPose = new Pose3d(0, 0, 0, Rotation3d.ZERO);

  public IntakePivotSim(TalonFX motor) {
    m_armSim = new SingleJointedArmSim(
      Models.singleJointedArmFromPhysicalConstants(
        IntakePivotConstants.GEARBOX,
        IntakePivotConstants.MOI.in(KilogramSquareMeters),
        IntakePivotConstants.GEARING.getMechanismToRotorRatio()
      ),
      IntakePivotConstants.GEARBOX,
      IntakePivotConstants.GEARING.getMechanismToRotorRatio(),
      IntakePivotConstants.LENGTH.baseUnitMagnitude(),
      IntakePivotConstants.SIM_LOWER_ANGLE.in(Radians),
      IntakePivotConstants.SIM_UPPER_ANGLE.in(Radians),
      false, // simulate gravity
      IntakePivotConstants.SIM_STARTING_POSITION.in(Radians)
    );

    m_motorSim = motor.getSimState();

    SimBattery.addLoad(this::getCurrentDrawAmps);
  }

  public void update() {
    m_motorSim.setSupplyVoltage(RoboRioSim.getVInVoltage());

    // The arm angle grows toward deployed, but the motor turns negative to deploy.
    m_armSim.setInputVoltage(-m_motorSim.getMotorVoltage());
    m_armSim.update(0.02);

    double rotorRotationsPerSecond =
      -Units.radiansToRotations(m_armSim.getVelocity()) *
      IntakePivotConstants.GEARING.getMechanismToRotorRatio();
    m_motorSim.setRotorVelocity(rotorRotationsPerSecond);
    m_motorSim.addRotorPosition(rotorRotationsPerSecond * 0.02);

    m_currentIntakePivotPose = new Pose3d(
      IntakePivotConstants.SIMULATION_STATIC_OFFSET_TRANSLATION,
      new Rotation3d(0, m_armSim.getAngle(), 0)
    );

    m_currentHopperPose = new Pose3d(
      IntakePivotConstants.HOPPER_TRAVEL_DISTANCE.times(
        m_armSim.getAngle() / IntakePivotConstants.SIM_UPPER_ANGLE.in(Radians)
      ),
      Meters.zero(),
      Meters.zero(),
      Rotation3d.ZERO
    );
  }

  public Pose3d getCurrentIntakePivotPose() {
    return m_currentIntakePivotPose;
  }

  public Pose3d getHopperSimPose() {
    return m_currentHopperPose;
  }

  public Angle getAngle() {
    return Radians.of(m_armSim.getAngle());
  }

  public double getCurrentDrawAmps() {
    return m_armSim.getCurrentDraw();
  }
}
