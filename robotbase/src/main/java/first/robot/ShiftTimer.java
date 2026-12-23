package first.robot;

import static org.wpilib.units.Units.Seconds;

import first.robot.util.MatchInfo;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Time;

/** Tracks which hub shift the match is in and whether our hub is active. */
public class ShiftTimer {

  public record ShiftInfo(Shift shift, boolean isHubActive, Time timeRemaining) {}

  public enum Shift {
    TRANSITION,
    SHIFT1,
    SHIFT2,
    SHIFT3,
    SHIFT4,
    ENDGAME,
    AUTO,
    DISABLED,
  }

  private static final Shift[] SHIFTS = Shift.values();

  private final Timer m_timer = new Timer();
  private final TelemetryTable m_telemetry = Telemetry.getTable("ShiftTimer");

  /** Call from the start() of every teleop and auto opmode, so shift times count from there. */
  public void start() {
    m_timer.restart();
  }

  /** Call every loop. */
  public void update() {
    // Restart every teleop length so back-to-back practice teleops keep cycling through shifts.
    if (RobotState.isTeleop() && m_timer.hasElapsed(ShiftConstants.TELEOP_LENGTH.in(Seconds))) {
      start();
    }

    ShiftInfo shiftInfo = getShiftInfo();
    m_telemetry.log("isHubActive", shiftInfo.isHubActive());
    m_telemetry.log("currentShift", shiftInfo.shift().toString());
    m_telemetry.log("shiftTimeRemainingSeconds", shiftInfo.timeRemaining().in(Seconds));
  }

  /** The alliance that won auto, from the game data ('R' or 'B'). Defaults to blue. */
  public Alliance getWinningAlliance() {
    String message = MatchState.getGameData().orElse("");
    if (message.length() > 0) {
      char character = message.charAt(0);
      if (character == 'R') {
        return Alliance.RED;
      } else if (character == 'B') {
        return Alliance.BLUE;
      }
    }
    return Alliance.BLUE;
  }

  public boolean[] getSchedule() {
    return getWinningAlliance() == MatchInfo.alliance()
      ? ShiftConstants.AUTO_WIN_SCHEDULE
      : ShiftConstants.AUTO_LOSE_SCHEDULE;
  }

  public ShiftInfo getShiftInfo() {
    Shift shift = Shift.DISABLED;
    boolean isHubActive = false;
    Time timeRemaining = Seconds.of(0);
    Time currentTime = Seconds.of(m_timer.get());

    if (RobotState.isAutonomous()) {
      shift = Shift.AUTO;
      isHubActive = true;
      timeRemaining = ShiftConstants.AUTO_LENGTH.minus(currentTime);
    }

    if (RobotState.isTeleopEnabled()) {
      boolean[] schedule = getSchedule();

      for (int i = 0; i < ShiftConstants.TELEOP_SHIFT_START_TIMES.length; i++) {
        if (
          currentTime.gte(ShiftConstants.TELEOP_SHIFT_START_TIMES[i]) &&
          currentTime.lt(ShiftConstants.TELEOP_SHIFT_END_TIMES[i])
        ) {
          shift = SHIFTS[i];
          isHubActive = schedule[i];
          timeRemaining = ShiftConstants.TELEOP_SHIFT_END_TIMES[i].minus(currentTime);
        }
      }
    }

    return new ShiftInfo(shift, isHubActive, timeRemaining);
  }
}
