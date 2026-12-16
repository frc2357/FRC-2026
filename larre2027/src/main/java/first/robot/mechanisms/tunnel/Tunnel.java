package first.robot.mechanisms.tunnel;

import static org.wpilib.units.Units.Value;

import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.Dimensionless;

import com.revrobotics.spark.SparkMax;

import first.robot.Constants.GENERAL_MOTOR;

/** A mechanism that represents the tunnel. */
public class Tunnel implements Mechanism {
    private final SparkMax m_motor = new SparkMax(TunnelConstants.MOTOR_CAN_PORT, TunnelConstants.MOTOR_DEVICE_ID, TunnelConstants.MOTOR_TYPE);

    /** Initializes a new mechanism representing the tunnel. */
    public Tunnel() {
        m_motor.configure(TunnelConstants.MOTOR_CONFIG, GENERAL_MOTOR.CONFIGURATION_RESET_MODE, GENERAL_MOTOR.CONFIGURATION_PERSIST_MODE);
    }

    /**
     * Sets the percentage of the tunnel output.
     * 
     * @param percentOutput The dimensionless percent output.
     */
    public void setSpeed(double percentOutput) {
        m_motor.setThrottle(percentOutput);
    }
    
    /**
     * Sets the percent output of the tunnel in Dimensionless units.
     * 
     * @param percentOutput The dimensionless percent output.
     */
    public void setSpeed(Dimensionless percentOutput) {
        setSpeed(percentOutput.in(Value));
    }

    /**
     * Sets the speed of the tunnel accoring to an axis value/percentage.
     * 
     * @param axisSpeed The dimensionless axis percentage.
     */
    public void setAxisSpeed(Dimensionless axisSpeed) {
        setSpeed(axisSpeed.times(TunnelConstants.AXIS_MAX_SPEED));
    }

    /**
     * Stops the movement of the tunnel.
     */
    public void stop() {
        m_motor.disable();
    }
}
