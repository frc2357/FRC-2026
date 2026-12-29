package first.robot.mechanisms.shooter.flywheel;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.Follower;
import first.robot.constants.CanID;
import org.wpilib.command3.Command;

public class Flywheel implements Mechanism {

    private final TalonFX m_left_motor = new TalonFX(CanID.LEFT_FLYWHEEL_MOTOR, new CANBus(CANPort.CAN_S0));
    private final TalonFX m_right_motor = new TalonFX(CanID.RIGHT_FLYWHEEL_MOTOR, new CANBus(CANPort.CAN_S0));
    private final Follower m_follower = new Follower(m_left_motor.getDeviceID(), MotorAlignmentValue.Opposed);

    public Flywheel()
    {
        m_right_motor.setControl(m_follower);
    }

    public double getThrottle()
    {
        return m_left_motor.getThrottle();
    }

    public double getRotationsPerSecond()
    {
        return m_left_motor.getVelocity().getValueAsDouble();
    }

    public Command setThrottle(double throttle) 
    {
        return this.runRepeatedly(() -> 
    {
        m_left_motor.setThrottle(throttle);
    }).whenCanceled(this::onCancel)
    .named("Set flywheel throttle");

    }

    private void onCancel() {
        m_left_motor.stopMotor();
    }

    public Command stop()
    {
        return this.run((coro) -> {
        m_left_motor.stopMotor();
    }).withPriority(Command.HIGHEST_PRIORITY).named("Stop flywheel");
    }

    public TunableDouble[] initFlywheelTunables() {
        return new TunableDouble[]{Tunables.addDouble("Flywheel Target RPS", 0.0), Tunables.addDouble("Flywheel Error RPS", 0.0)};
    }
}