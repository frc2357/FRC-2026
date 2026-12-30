package first.robot.mechanisms.intake.intakePivot;

import com.ctre.phoenix6.hardware.TalonFX;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableDouble;

import com.ctre.phoenix6.CANBus;
import first.robot.constants.CanID;

import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.system.Timer;


public class IntakePivot implements Mechanism {
    public static final TalonFX m_pivotMotor = new TalonFX(CanID.INTAKE_PIVOT_MOTOR, new CANBus(CANPort.CAN_S0));

    public IntakePivot() {}

    public double getEncoderPosition()
    {
        System.out.print(m_pivotMotor.getPosition().getValueAsDouble());
        return m_pivotMotor.getPosition().getValueAsDouble();
    }
    
    //The idea is to run the motor until it can't move further anymore then stop it.
    public Command intakeMove(boolean moveUp)
    {
        
        return this.run((coro) -> {
            double lastAngle = getEncoderPosition();
            double changeAngle;
            double throttleSign = moveUp ? 1 : -1;
            Timer timer = new Timer();

            m_pivotMotor.setThrottle(IntakePivotConstants.INTAKE_PIVOT_THROTTLE * throttleSign);
            Telemetry.getTable("intake pivot").log("throttle", m_pivotMotor.getThrottle());
            do {
                timer.start();
                coro.waitUntil(() -> timer.get() > IntakePivotConstants.INTAKE_PIVOT_MOVE_PAUSE_TIME);
                changeAngle = lastAngle - getEncoderPosition();
                lastAngle = getEncoderPosition();
                Telemetry.getTable("intake pivot").log("change angle", changeAngle);
                Telemetry.getTable("intake pivot").log("last angle", lastAngle);
                coro.yield();
            } while(Math.abs(changeAngle) > IntakePivotConstants.INTAKE_PIVOT_STOP_TOLERANCE);

            m_pivotMotor.setThrottle(0);
            m_pivotMotor.stopMotor();

        }).whenCanceled(this::onCancel)
        .named("Move intake pivot");

    }

    private void onCancel() {
        m_pivotMotor.stopMotor();
    }

    private Command stopMotor() {
        return this.run((coro) -> {
            m_pivotMotor.stopMotor();
        }).withPriority(Command.HIGHEST_PRIORITY).named("Stop intake pivot");
    }
}