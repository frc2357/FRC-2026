package frc.robot.commands.auto;

import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;

public class FlipTest extends AutoBase {

  protected AutoRoutine m_routine;
  protected AutoTrajectory m_startTraj;

  /**
   * This will initialize an auto routine
   * Will create the first trajectory, and set the routine to wait, reset odometry, and run the first trajectory
   * @param name Name of the auto routine
   */
  public FlipTest() {
    super("FlipTest");
  }

  @Override
  public AutoRoutine getRoutine() {
    return AutoMaker.newAuto(m_name).routine();
  }
}
