package first.robot;

import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.spark.SparkLowLevel.MotorType;

public final class Constants {
    public static final class FLOOR {
        public static final CANPort MOTOR_CAN_PORT = CANPort.CAN_D0;
        public static final int MOTOR_DEVICE_ID = 0;
        public static final MotorType MOTOR_TYPE = MotorType.kBrushless;
    }
}
