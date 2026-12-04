package first.robot.mechanisms;

import org.wpilib.command3.Mechanism;

import com.revrobotics.spark.SparkMax;

import first.robot.Constants.FLOOR;

public class Floor implements Mechanism {
    private final SparkMax m_motor = new SparkMax(FLOOR.MOTOR_CAN_PORT, FLOOR.MOTOR_DEVICE_ID, FLOOR.MOTOR_TYPE);

    public Floor() {}
}
