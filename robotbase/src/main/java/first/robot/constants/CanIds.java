package first.robot.constants;

import com.ctre.phoenix6.CANBus;
import org.wpilib.hardware.bus.CANPort;

/**
 * Every CAN bus and CAN ID. IDs are never reused, even across buses. The swerve devices (Pigeon 5,
 * modules 11-22) live in the generated {@code TunerConstants}, which declares its own CANivore bus.
 */
public final class CanIds {

  // REV devices take the port; Phoenix devices take a CANBus built from the same port.
  public static final CANPort MECHANISM_PORT = CANPort.CAN_S0;
  public static final CANBus MECHANISM_BUS = new CANBus(MECHANISM_PORT);

  public static final int FLOOR_MOTOR = 23;
  public static final int LEFT_INTAKE_RUNNER_MOTOR = 24;
  public static final int RIGHT_INTAKE_RUNNER_MOTOR = 25;
  public static final int HOOD_MOTOR = 28;
  public static final int LEFT_SHOOTER_MOTOR = 29;
  public static final int RIGHT_SHOOTER_MOTOR = 30;
  public static final int FEEDER_MOTOR = 32;
  public static final int INTAKE_PIVOT_MOTOR = 33;
  public static final int TUNNEL_MOTOR = 34;
  public static final int KICKER_MOTOR = 35;
}
