package first.robot.mechanisms.shooter;

import org.wpilib.command3.Command;

import first.robot.mechanisms.shooter.flywheel.Flywheel;

public class Shooter {
    private final Flywheel flywheel = new Flywheel();

    public Shooter() {}

    public Command SetFlywheelThrottle(double throttle) {
        return flywheel.setThrottle(throttle);
    }

    public double getFlywheelThrottle() {
        return flywheel.getThrottle();
    }

    public Command stopFlywheel() {
        return flywheel.stop();
    }
}
