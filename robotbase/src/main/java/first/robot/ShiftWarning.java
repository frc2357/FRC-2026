package first.robot;

import first.robot.ShiftTimer.Shift;
import first.robot.ShiftTimer.ShiftInfo;
import org.wpilib.command3.Trigger;

/** Fires once per shift, shortly before our hub becomes active. */
public class ShiftWarning {

  private final ShiftTimer m_shiftTimer;
  private boolean m_hasWarned = false;
  private Shift m_currentShift = Shift.DISABLED;

  public ShiftWarning(ShiftTimer shiftTimer) {
    m_shiftTimer = shiftTimer;
  }

  // Has a side effect (the once-per-shift latch). A v3 Trigger polls it exactly once per loop,
  // which is what the latch needs.
  private boolean shouldWarn() {
    ShiftInfo shiftInfo = m_shiftTimer.getShiftInfo();

    if (m_currentShift != shiftInfo.shift()) {
      m_hasWarned = false;
      m_currentShift = shiftInfo.shift();
    }

    if (isHubAboutToActivate(shiftInfo) && !m_hasWarned) {
      m_hasWarned = true;
      return true;
    }
    return false;
  }

  private boolean isHubAboutToActivate(ShiftInfo shiftInfo) {
    return (
      !shiftInfo.isHubActive() &&
      shiftInfo.timeRemaining().lt(ScoringConstants.TIME_TO_WARN_FOR_ACTIVE_HUB)
    );
  }

  /** Create this once (in an opmode constructor); each Trigger runs its own latch. */
  public Trigger warn() {
    return new Trigger(this::shouldWarn);
  }
}
