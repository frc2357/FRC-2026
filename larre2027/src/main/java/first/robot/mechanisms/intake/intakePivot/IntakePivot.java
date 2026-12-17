package first.robot.mechanisms.intake.intakePivot;

import com.ctre.phoenix6.hardware.TalonFX;
import java.util.function.Supplier;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import first.robot.constants.CanID;
import org.wpilib.command3.Command;


public class IntakePivot implements Mechanism {
    public static final TalonFX m_pivotMotor = new TalonFX(CanID.INTAKE_PIVOT_MOTOR, new CANBus(CANPort.CAN_S0));
    private final Supplier<Double> m_motorPosition = getEncoderPositionSupplier();

    IntakePivot() {}

    public double getEncoderPosition()
    {
        return m_pivotMotor.getPosition(false).getValueAsDouble();
    }

    public Supplier<Double> getEncoderPositionSupplier()
    {
        return () -> m_pivotMotor.getPosition(false).getValueAsDouble();
    }
    
    //The idea is to run the motor until it can't move further anymore then stop it.
    public Command intakeUp()
    {
        return this.run((coro) -> {
            double lastAngle = m_motorPosition.get();
            double changeAngle = 10;

            m_pivotMotor.setThrottle(-1);

            while(Math.abs(changeAngle) > 1)
            {
                // reminds me of some fibonacci algorythms but opposite now
                changeAngle = lastAngle - m_motorPosition.get();
                lastAngle = m_motorPosition.get();
                coro.yield();
            }

            m_pivotMotor.setThrottle(0);

        }).named("Lift intake up");

    }

    public Command intakeDown()
    {
        return this.run((coro) -> {
            double lastAngle = m_motorPosition.get();
            double changeAngle = 10;

            m_pivotMotor.setThrottle(-1);

            while(Math.abs(changeAngle) > 1)
            {
                changeAngle = lastAngle - m_motorPosition.get();
                lastAngle = m_motorPosition.get();
                coro.yield();
            }

            m_pivotMotor.setThrottle(0);

        }).named("Lift intake down");
    }
}