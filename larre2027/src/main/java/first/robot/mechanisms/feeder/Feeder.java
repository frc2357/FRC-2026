package first.robot.mechanisms.feeder;

import static org.wpilib.units.Units.Value;

import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.Dimensionless;

import com.revrobotics.spark.SparkMax;

import first.robot.Constants.GENERAL_MOTOR;

/** A mechanism that represents the feeder. */
public class Feeder implements Mechanism {
  private final SparkMax m_motor = new SparkMax(FeederConstants.MOTOR_CAN_PORT, FeederConstants.MOTOR_DEVICE_ID,
      FeederConstants.MOTOR_TYPE);

  /** Initializes a mechanism that represents the feeder. */
  public Feeder() {
    m_motor.configure(FeederConstants.MOTOR_CONFIG, GENERAL_MOTOR.CONFIGURATION_RESET_MODE,
        GENERAL_MOTOR.CONFIGURATION_PERSIST_MODE);
  }

  /**
   * Sets the percentage of the feeder's output.
   * 
   * @param percentOutput The dimensionless percent output.
   */
  public void setSpeed(double percentOutput) {
    m_motor.setThrottle(percentOutput);
  }

  /**
   * Sets the percent output of the feeder in Dimensionless units.
   * 
   * @param percentOutput The dimensionless percent output.
   */
  public void setSpeed(Dimensionless percentOutput) {
    setSpeed(percentOutput.in(Value));
  }

  /**
   * Sets the speed of the feeder accoring to an axis value/percentage.
   * 
   * @param axisSpeed The dimensionless axis speed.
   */
  public void setAxisSpeed(Dimensionless axisSpeed) {
    setSpeed(axisSpeed.times(FeederConstants.AXIS_MAX_SPEED));
  }

  /**
   * Stops the movement of the feeder.
   */
  public void stop() {
    m_motor.disable();
  }
}
