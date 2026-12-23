package first.robot.mechanisms.intake;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import first.robot.mechanisms.intake.intakePivot.IntakePivot;

public class Intake implements Mechanism {
    private final IntakePivot m_intakePivot = new IntakePivot();

    public Intake() {}

    public Command intakeMove(boolean position) {
        return m_intakePivot.intakeMove(position);
    }
    
}
