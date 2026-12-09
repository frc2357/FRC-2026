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
    private final Follower follower = new Follower(m_left_motor.getDeviceID(), MotorAlignmentValue.Opposed);

    public Flywheel()
    {
        m_right_motor.setControl(follower);
    }

    /**
     * Get the throttle of the flywheel
     * @return The throttle of the flywheel
     */
    public double getThrottle()
    {
        return m_left_motor.getThrottle();
    }

    /**
     * Get the rotations per second of the flywheel
     * @return The rotations per second
     */
    public double getRotationsPerSecond()
    {
        return m_left_motor.getVelocity().getValueAsDouble();
    }

    /**
     * Command to set the flywheel to a certain throttle, recommended to use keepRotationsPerSecond instead
     * @param throttle The throttle to set the flywheel to
     * @return A command that sets the flywheel to the given throttle
     */
    public Command setThrottle(double throttle) 
    {
        return this.runRepeatedly(() -> 
    {
        m_left_motor.setThrottle(throttle);
    }).named("Set rotations per second flywheel");

    }

    /**
     * Command to set and keep a certain rotations per second
     * @param t_targetRPS The target rotations per second
     * @param t_errorRPS How many rotations per second of error the flywheel doesn't correct
     */
    public Command keepRotationsPerSecond(TunableDouble t_targetRPS, TunableDouble t_errorRPS)
    {
        return this.run((coro) -> {
            double targetRPS;
            double errorRPS;
            double guess;
            double currentRPS;
            while (true) {
                targetRPS = t_targetRPS.get();
                errorRPS = t_errorRPS.get();
                guess = getThrottle();
                currentRPS = getRotationsPerSecond();
                if (currentRPS + errorRPS < targetRPS) {
                    guess = Math.max(-1, Math.min(1, targetRPS / (currentRPS + errorRPS) * guess));
                } else if(getRotationsPerSecond() - errorRPS > targetRPS) {
                    guess = Math.max(-1, Math.min(1, targetRPS / (currentRPS - errorRPS) * guess));
                }
                m_left_motor.setThrottle(guess);
                coro.yield();
            }
    }).named("Keep rotations per second flywheel");
    }


    /**
     * Command to stop the flywheel
     * @return
     */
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