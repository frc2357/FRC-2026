package first.robot.mechanisms.intake.intakePivot;

import com.ctre.phoenix6.hardware.TalonFX;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.bus.CANPort;
import com.ctre.phoenix6.CANBus;
import first.robot.constants.CanID;
import org.wpilib.command3.Command;


public class IntakePivot implements Mechanism {
    public static final TalonFX m_pivotMotor = new TalonFX(CanID.INTAKE_PIVOT_MOTOR, new CANBus(CANPort.CAN_S0));

    IntakePivot() {}

    public Command liftUp()
    {
        return this.run((coro) -> {
            
        }).named("Lift intake up");

    }
}