package first.robot.opmodes;

import first.robot.Robot;
import first.robot.controls.TuningControls;
import org.wpilib.opmode.Teleop;

/** Match Teleop plus the shooter tuning controller. A teleop so it can run in practice matches. */
@Teleop(name = "Tuning Teleop")
public class TuningTeleop extends MatchTeleop {

  public TuningTeleop(Robot robot) {
    super(robot);
    new TuningControls(robot);
  }
}
