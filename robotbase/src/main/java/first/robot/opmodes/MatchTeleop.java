package first.robot.opmodes;

import first.robot.Robot;
import first.robot.ShiftWarning;
import first.robot.controls.CoDriverControls;
import first.robot.controls.DriverControls;
import first.robot.mechanisms.SuperMechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

@Teleop(name = "Match Teleop")
public class MatchTeleop extends PeriodicOpMode {

  private final Robot m_robot;

  public MatchTeleop(Robot robot) {
    m_robot = robot;
    SuperMechanism superMechanism = robot.superMechanism;

    DriverControls driverControls = new DriverControls(robot);
    new CoDriverControls(robot);

    superMechanism.swerve.setDefaultCommand(
      superMechanism.swerve.driveWithJoysticks(
        driverControls::getLeftX,
        driverControls::getLeftY,
        driverControls::getRightX
      )
    );
    superMechanism.launcher.setDefaultCommands();

    // Only on the field, so it doesn't rumble constantly during drive practice.
    new ShiftWarning(robot.shiftTimer)
      .warn()
      .and(RobotState::isFMSAttached)
      .onTrue(driverControls.rumble());
  }

  @Override
  public void start() {
    m_robot.shiftTimer.start();
  }
}
