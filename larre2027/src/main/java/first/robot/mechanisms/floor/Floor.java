package first.robot.mechanisms.floor;

import static org.wpilib.units.Units.Value;

import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.Dimensionless;

import com.revrobotics.spark.SparkMax;

import first.robot.Constants.GENERAL_MOTOR;

/** A mechanism that represents the floor that captured balls will be held. */
public class Floor implements Mechanism {
    private final SparkMax m_motor = new SparkMax(FloorConstants.MOTOR_CAN_PORT, FloorConstants.MOTOR_DEVICE_ID, FloorConstants.MOTOR_TYPE);

    /** Initializes a new mechanism representing the ball floor. */
    public Floor() {
        m_motor.configure(FloorConstants.MOTOR_CONFIG, GENERAL_MOTOR.CONFIGURATION_RESET_MODE, GENERAL_MOTOR.CONFIGURATION_PERSIST_MODE);
    }

    /**
     * Sets the percentage of the floor roller output.
     * 
     * @param percentOutput The dimensionless percent output.
     */
    public void setSpeed(double percentOutput) {
        m_motor.setThrottle(percentOutput);
    }
    
    /**
     * Sets the percent output of the floor's rollers in Dimensionless units.
     * 
     * @param percentOutput The dimensionless percent output.
     */
    public void setSpeed(Dimensionless percentOutput) {
        setSpeed(percentOutput.in(Value));
    }

    /**
     * Sets the speed of the floor's rollers accoring to an axis value/percentage.
     * 
     * @param axisSpeed The dimensionless axis percentage.
     */
    public void setAxisSpeed(Dimensionless axisSpeed) {
        setSpeed(axisSpeed.times(FloorConstants.AXIS_MAX_SPEED));
    }

    /**
     * Stops the movement of the floor's rollers.
     */
    public void stop() {
        m_motor.disable();
    }
}
