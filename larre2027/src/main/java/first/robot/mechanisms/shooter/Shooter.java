package first.robot.mechanisms.shooter;

import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.telemetry.Telemetry;

import first.robot.mechanisms.shooter.flywheel.Flywheel;

public class Shooter {
    private final Flywheel m_flywheel = new Flywheel();

    public Shooter() {}

    public Command setFlywheelThrottle(double throttle) {
        return m_flywheel.setThrottle(throttle);
    }

    public Command setFlywheelThrottle(Supplier<Double> throttle) {
        return m_flywheel.setThrottleWithSupplier(throttle);
    }

    public double getFlywheelThrottle() {
        return m_flywheel.getThrottle();
    }

    public Command stopFlywheel() {
        return m_flywheel.stop();
    }
}
