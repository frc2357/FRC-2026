package first.robot.controls;

import first.robot.Robot;
import first.robot.ShooterCurveManager;
import first.robot.ShotCalculator;
import first.robot.constants.ControllerPorts;
import first.robot.mechanisms.launcher.hood.HoodConstants;
import first.robot.mechanisms.launcher.shooter.ShooterConstants;
import first.robot.networktables.CurveTuner;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.preferences.Preferences;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.measure.Distance;

/**
 * Shooter curve tuning: pick a distance with the bumpers, drive there with the right trigger, then
 * nudge the hood (Y/A) and shooter (d-pad up/down) values for that distance. Construct in an opmode
 * constructor.
 */
public class TuningControls {

  private final CommandXboxController m_controller = new CommandXboxController(
    ControllerPorts.TUNING
  );
  private final TelemetryTable m_telemetry = Telemetry.getTable("TuningControls");

  private int m_currentSetpointIndex = 0;

  public TuningControls(Robot robot) {
    ShooterCurveManager curves = robot.shooterCurveManager;
    ShotCalculator shot = robot.shotCalculator;

    m_controller
      .leftBumper()
      .onTrue(
        Command.noRequirements(coro -> cyclePreviousSetpoint()).named(
          "Tuning Controls: previous setpoint"
        )
      );
    m_controller
      .rightBumper()
      .onTrue(
        Command.noRequirements(coro -> cycleNextSetpoint()).named(
          "Tuning Controls: next setpoint"
        )
      );
    m_controller
      .y()
      .onTrue(tuneCurveValue(curves.getScoringHoodCurve(), HoodConstants.TUNING_STEP.magnitude()));
    m_controller
      .a()
      .onTrue(
        tuneCurveValue(curves.getScoringHoodCurve(), -HoodConstants.TUNING_STEP.magnitude())
      );
    m_controller
      .dpadUp()
      .onTrue(
        tuneCurveValue(curves.getScoringShooterCurve(), ShooterConstants.TUNING_STEP.magnitude())
      );
    m_controller
      .dpadDown()
      .onTrue(
        tuneCurveValue(curves.getScoringShooterCurve(), -ShooterConstants.TUNING_STEP.magnitude())
      );
    m_controller
      .rightTrigger()
      .whileTrue(
        robot.superMechanism.swerve.driveToTuningDistance(
          this::getCurrentSetpoint,
          shot::getDistance,
          shot::getCalculatedDriveAngle
        )
      );

    logCurrentSetpoint();
  }

  private Distance getCurrentSetpoint() {
    return ShooterCurveManager.SHOT_POINT_ARRAY[m_currentSetpointIndex];
  }

  private void cyclePreviousSetpoint() {
    if (m_currentSetpointIndex > 0) {
      m_currentSetpointIndex--;
    }
    logCurrentSetpoint();
  }

  private void cycleNextSetpoint() {
    if (m_currentSetpointIndex < ShooterCurveManager.SHOT_POINT_ARRAY.length - 1) {
      m_currentSetpointIndex++;
    }
    logCurrentSetpoint();
  }

  private void logCurrentSetpoint() {
    Distance currentDistance = getCurrentSetpoint();
    m_telemetry.log(
      "currentSetpoint",
      String.format(
        "Setpoint: %.2f %s",
        currentDistance.magnitude(),
        currentDistance.unit().symbol()
      )
    );
  }

  /**
   * Adds {@code delta} (in the curve's value unit) to the curve point at the current setpoint and
   * saves it to Preferences so it survives a reboot.
   */
  private Command tuneCurveValue(CurveTuner<DistanceUnit, Distance, ?, ?> tuner, double delta) {
    return Command.noRequirements(coro -> {
      String key = tuner.getPreferencesKey(getCurrentSetpoint());
      double newValue = Preferences.getDouble(key, 0) + delta;
      Preferences.setDouble(key, newValue);
      tuner.updateCurveValue(getCurrentSetpoint(), newValue);
    }).named("Tuning Controls: tune " + tuner.getName());
  }
}
