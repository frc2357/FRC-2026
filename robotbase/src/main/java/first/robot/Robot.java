// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Timer;

import com.ctre.phoenix6.SignalLogger;
import com.revrobotics.util.StatusLogger;

import first.robot.constants.FieldLocations;
import first.robot.mechanisms.SuperMechanism;
import first.robot.mechanisms.launcher.shooter.ShooterConstants;
import first.robot.mechanisms.swerve.SwerveConstants;
import first.robot.mechanisms.swerve.SwerveTelemetry;
import first.robot.util.MatchInfo;
import first.robot.util.SimBattery;
import first.robot.vision.CameraManager;

@Logged
public class Robot extends OpModeRobot {

  // Built while Robot is constructed, so every mechanism's periodic is globally
  // scoped (plan §2).
  public final SuperMechanism superMechanism = new SuperMechanism();

  public final ShooterCurveManager shooterCurveManager = new ShooterCurveManager();
  public final ShiftTimer shiftTimer = new ShiftTimer();
  public final ShotCalculator shotCalculator = new ShotCalculator(
      superMechanism.swerve,
      shooterCurveManager,
      shiftTimer);

  private final CameraManager m_cameraManager = new CameraManager(superMechanism.swerve);
  private final SwerveTelemetry m_swerveTelemetry = new SwerveTelemetry(
      SwerveConstants.MAX_SPEED);
  private final Timer m_curveUpdateTimer = new Timer();
  private final RobotSim m_robotSim = RobotBase.isSimulation() ? new RobotSim(superMechanism) : null;

  public Robot() {
    superMechanism.swerve.registerTelemetry(m_swerveTelemetry::telemeterize);

    // Load the AprilTag field now; loading it on first use causes a loop overrun.
    FieldLocations.FIELD_LAYOUT.getTags();

    SignalLogger.enableAutoLogging(false);
    SignalLogger.stop();
    StatusLogger.disableAutoLogging();

    DataLogManager.logNetworkTables(true);
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());

    // Scheduled during construction, so it's global and runs even while disabled
    // (plan §2, U8).
    Scheduler.getDefault().schedule(superMechanism.swerve.initializeFromDriverStation());

    m_curveUpdateTimer.start();
  }

  @Override
  public void robotPeriodic() {
    // Order matters: the pose estimate feeds the shot calculation, which commands
    // then use.
    m_cameraManager.update();
    m_cameraManager.addSwerveEstimates(superMechanism.swerve::addVisionMeasurement);
    shotCalculator.update();
    shiftTimer.update();

    // Pick up curve values tuned on the dashboard, except at competition.
    if (!MatchInfo.isCompetition() &&
        m_curveUpdateTimer.advanceIfElapsed(ShooterConstants.CURVE_UPDATE_INTERVAL.in(Seconds))) {
      shooterCurveManager.updateCurveValues();
    }

    Scheduler.getDefault().run();
    Epilogue.update(this);
  }

  @Override
  public void disabledInit() {
    // Commands can't run while disabled, so stop the hardware directly (plan U2).
    superMechanism.stopAllMotors();
  }

  @Override
  public void simulationPeriodic() {
    m_robotSim.update();
    // Runs after robotPeriodic, so every mechanism sim has updated this loop.
    SimBattery.update();
  }
}
