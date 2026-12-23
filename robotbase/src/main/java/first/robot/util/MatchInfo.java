package first.robot.util;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.MatchType;

/**
 * Helpers on top of {@link MatchState} for match information from the Driver
 * Station.
 *
 * <p>
 * Replaces robotbase's static {@code Robot.alliance} / {@code Robot.matchType}
 * fields, which were
 * written once by the SetAlliance / SetMatchType commands (plan U8). Values
 * here are queried each
 * call, so they are always current. For the raw values, use {@link MatchState}
 * directly.
 */
public final class MatchInfo {

  /**
   * The alliance reported by the DS, falling back to {@link Alliance#BLUE} when
   * unknown.
   */
  public static Alliance alliance() {
    return MatchState.getAlliance().orElse(Alliance.BLUE);
  }

  /** True only when the DS has reported the red alliance. */
  public static boolean isRed() {
    return MatchState.getAlliance().orElse(null) == Alliance.RED;
  }

  /**
   * True during qualification or elimination matches. Used to disable tuning
   * behavior (shooter
   * curve reloads, tuning controls) at competition.
   */
  public static boolean isCompetition() {
    MatchType type = MatchState.getMatchType();
    return type == MatchType.QUALIFICATION || type == MatchType.ELIMINATION;
  }
}
