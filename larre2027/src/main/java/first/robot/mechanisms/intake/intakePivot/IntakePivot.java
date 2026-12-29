package first.robot.mechanisms.intake.intakePivot;

import com.ctre.phoenix6.hardware.TalonFX;
import java.util.function.Supplier;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;

import org.wpilib.tunable.TunableDouble;

import com.ctre.phoenix6.CANBus;
import first.robot.constants.CanID;
import org.wpilib.command3.Command;


public class IntakePivot implements Mechanism {
    public static final TalonFX m_pivotMotor = new TalonFX(CanID.INTAKE_PIVOT_MOTOR, new CANBus(CANPort.CAN_S0));
    private final TunableDouble m_motorPosition = TunableDouble.create(IntakePivotConstants.INTAKE_PIVOT_STOP_TOLERANCE);

    public IntakePivot() {}

    public double getEncoderPosition()
    {
        return m_pivotMotor.getPosition().getValueAsDouble();
    }
    
    //The idea is to run the motor until it can't move further anymore then stop it.
    public Command intakeMove(boolean moveUp)
    {
        return this.run((coro) -> {
            double lastAngle = m_motorPosition.get();
            double changeAngle;
            double throttleSign = moveUp ? 1 : -1;

            m_pivotMotor.setThrottle(IntakePivotConstants.INTAKE_PIVOT_THROTTLE * throttleSign);
            
            do {
                changeAngle = lastAngle - m_motorPosition.get();
                lastAngle = m_motorPosition.get();
                coro.yield();
            } while(Math.abs(changeAngle) > IntakePivotConstants.INTAKE_PIVOT_STOP_TOLERANCE);

            m_pivotMotor.setThrottle(IntakePivotConstants.INTAKE_PIVOT_STOP_THROTTLE);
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