package first.robot.mechanisms.intake.intakeRunner;

import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import first.robot.constants.CanID;

public class IntakeRunner implements Mechanism {
    private final TalonFX m_left_motor = new TalonFX(CanID.LEFT_INTAKE_RUNNER_MOTOR, new CANBus(CANPort.CAN_S0));
    private final TalonFX m_right_motor = new TalonFX(CanID.RIGHT_INTAKE_RUNNER_MOTOR, new CANBus(CANPort.CAN_S0));
    private final Follower m_follower = new Follower(m_left_motor.getDeviceID(), MotorAlignmentValue.Opposed);

    public IntakeRunner()
    {
        m_right_motor.setControl(m_follower);
    }

    public void setThrottle(double throttle) {
        m_left_motor.setThrottle(throttle);
    }

    public void stop() {
        m_left_motor.setThrottle(0.0);
    }

    public double getThrottle() {
        return m_left_motor.getThrottle();
    }
}
