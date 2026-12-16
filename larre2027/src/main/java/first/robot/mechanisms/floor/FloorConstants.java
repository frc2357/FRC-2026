package first.robot.mechanisms.floor;

import static org.wpilib.units.Units.Percent;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Dimensionless;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

public class FloorConstants {
    public static final CANPort MOTOR_CAN_PORT = CANPort.CAN_D0;
    public static final int MOTOR_DEVICE_ID = 23;
    public static final MotorType MOTOR_TYPE = MotorType.kBrushless;
    public static final SparkMaxConfig MOTOR_CONFIG = (SparkMaxConfig) new SparkMaxConfig()
            .idleMode(IdleMode.kCoast)
            .inverted(true)
            .smartCurrentLimit(40, 20)
            .openLoopRampRate(0.25)
            .voltageCompensation(10);

    public static final Dimensionless AXIS_MAX_SPEED = Percent.of(100);
}
