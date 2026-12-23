package first.robot.mechanisms.launcher.hood;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import first.robot.util.SimBattery;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.units.measure.Angle;

public class HoodSim {

  private final SingleJointedArmSim m_armSim;
  private final SparkMaxSim m_motorSim;

  private Pose3d m_currentPose = new Pose3d(
    HoodConstants.SIMULATION_STATIC_OFFSET_TRANSLATION,
    Rotation3d.ZERO
  );

  public HoodSim(SparkMax motor) {
    m_armSim = new SingleJointedArmSim(
      Models.singleJointedArmFromPhysicalConstants(
        HoodConstants.GEARBOX,
        SingleJointedArmSim.estimateMOI(
          HoodConstants.LENGTH.baseUnitMagnitude(),
          HoodConstants.MASS.baseUnitMagnitude()
        ),
        HoodConstants.GEARING.getMechanismToRotorRatio()
      ),
      HoodConstants.GEARBOX,
      HoodConstants.GEARING.getMechanismToRotorRatio(),
      HoodConstants.LENGTH.baseUnitMagnitude(),
      HoodConstants.LOWER_ANGLE_LIMIT.in(Radians),
      HoodConstants.UPPER_ANGLE_LIMIT.in(Radians),
      false, // simulate gravity
      HoodConstants.SIM_STARTING_POSITION.in(Radians)
    );

    m_motorSim = new SparkMaxSim(motor, HoodConstants.GEARBOX);

    SimBattery.addLoad(this::getCurrentDrawAmps);
  }

  public void update() {
    m_armSim.setInput(
      m_motorSim.getAppliedOutput() * RoboRioSim.getVInVoltage()
    );

    m_armSim.update(0.02);

    // The closed-loop feedback sensor is the absolute encoder, so the Spark sim works in encoder
    // units. iterate() integrates the velocity it is given into its own position, runs the
    // closed loop against that position, and copies it into the absolute encoder sim. Sync its
    // position to the arm first (backed off one step, since iterate adds velocity * dt) so it
    // starts at the arm's angle and never drifts from it.
    double encoderRotations = HoodConstants.toEncoderRotations(
      Radians.of(m_armSim.getAngle())
    );
    double encoderRotationsPerMinute =
      Units.radiansPerSecondToRotationsPerMinute(m_armSim.getVelocity()) *
      HoodConstants.ENCODER_GEARING.getMechanismToRotorRatio();

    m_motorSim.setPosition(encoderRotations - (encoderRotationsPerMinute / 60.0) * 0.02);
    // iterate() estimates motor current from the velocity it is given, treating it as motor speed.
    // Encoder RPM is ~45x slower than the motor, so that estimate looks like a stall and the
    // current limit would clamp the output. iterate() applies the limit using the previous current
    // before overwriting it, so give it the arm sim's real motor current first.
    m_motorSim.setMotorCurrent(Math.abs(m_armSim.getCurrentDraw()));
    m_motorSim.iterate(encoderRotationsPerMinute, RoboRioSim.getVInVoltage(), 0.02);

    m_currentPose = new Pose3d(
      HoodConstants.SIMULATION_STATIC_OFFSET_TRANSLATION,
      new Rotation3d(
        Radians.of(-m_armSim.getAngle()),
        Degrees.zero(),
        Degrees.zero()
      )
    );
  }

  public Pose3d getPose() {
    return m_currentPose;
  }

  public Angle getAngle() {
    return Radians.of(m_armSim.getAngle());
  }

  public double getCurrentDrawAmps() {
    return m_armSim.getCurrentDraw();
  }
}
