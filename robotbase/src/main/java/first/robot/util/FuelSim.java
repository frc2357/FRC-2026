// Adapted from https://github.com/hammerheads5000/FuelSim
package first.robot.util;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.LinearVelocity;

/**
 * Simulates fuel on the field: gravity, drag, bounces off the field, hubs, trenches, the robot and
 * each other, intaking, and scoring.
 */
public class FuelSim {

  protected static final double PERIOD_SECONDS = 0.02;
  // In meters per second squared.
  protected static final Translation3d GRAVITY = new Translation3d(0, 0, -9.81);
  // Room temperature dry air density: https://en.wikipedia.org/wiki/Density_of_air#Dry_air
  protected static final double AIR_DENSITY_KILOGRAMS_PER_CUBIC_METER = 1.2041;
  // Coefficients of restitution (unitless).
  protected static final double FIELD_COR = Math.sqrt(22 / 51.5);
  protected static final double FUEL_COR = 0.5;
  protected static final double NET_COR = 0.2;
  protected static final double ROBOT_COR = 0.1;
  protected static final double FUEL_RADIUS_METERS = 0.075;
  protected static final double FIELD_LENGTH_METERS = 16.51;
  protected static final double FIELD_WIDTH_METERS = 8.04;
  protected static final double TRENCH_WIDTH_METERS = 1.265;
  protected static final double TRENCH_BLOCK_WIDTH_METERS = 0.305;
  protected static final double TRENCH_HEIGHT_METERS = 0.565;
  protected static final double TRENCH_BAR_HEIGHT_METERS = 0.102;
  protected static final double TRENCH_BAR_WIDTH_METERS = 0.152;
  // Fraction of horizontal velocity lost per second while rolling on the ground.
  protected static final double FRICTION_PER_SECOND = 0.1;
  protected static final double FUEL_MASS_KILOGRAMS = 0.448 * 0.45392;
  protected static final double FUEL_CROSS_AREA_SQUARE_METERS =
    Math.PI * FUEL_RADIUS_METERS * FUEL_RADIUS_METERS;
  // Drag coefficient of a smooth sphere (unitless):
  // https://en.wikipedia.org/wiki/Drag_coefficient#/media/File:14ilf1l.svg
  protected static final double DRAG_COEFFICIENT = 0.47;
  // Drag force = this * speed^2, in kilograms per meter.
  protected static final double DRAG_FORCE_FACTOR_KILOGRAMS_PER_METER =
    0.5 * AIR_DENSITY_KILOGRAMS_PER_CUBIC_METER * DRAG_COEFFICIENT * FUEL_CROSS_AREA_SQUARE_METERS;

  // Floor, bump and trench edges as line segments in the XZ plane (all in meters), each spanning
  // the Y range from its start to its end.
  protected static final Translation3d[] FIELD_XZ_LINE_STARTS = {
    new Translation3d(0, 0, 0),
    new Translation3d(3.96, 1.57, 0),
    new Translation3d(3.96, FIELD_WIDTH_METERS / 2 + 0.60, 0),
    new Translation3d(4.61, 1.57, 0.165),
    new Translation3d(4.61, FIELD_WIDTH_METERS / 2 + 0.60, 0.165),
    new Translation3d(FIELD_LENGTH_METERS - 5.18, 1.57, 0),
    new Translation3d(FIELD_LENGTH_METERS - 5.18, FIELD_WIDTH_METERS / 2 + 0.60, 0),
    new Translation3d(FIELD_LENGTH_METERS - 4.61, 1.57, 0.165),
    new Translation3d(FIELD_LENGTH_METERS - 4.61, FIELD_WIDTH_METERS / 2 + 0.60, 0.165),
    new Translation3d(3.96, TRENCH_WIDTH_METERS, TRENCH_HEIGHT_METERS),
    new Translation3d(3.96, FIELD_WIDTH_METERS - 1.57, TRENCH_HEIGHT_METERS),
    new Translation3d(FIELD_LENGTH_METERS - 5.18, TRENCH_WIDTH_METERS, TRENCH_HEIGHT_METERS),
    new Translation3d(
      FIELD_LENGTH_METERS - 5.18,
      FIELD_WIDTH_METERS - 1.57,
      TRENCH_HEIGHT_METERS
    ),
    new Translation3d(
      4.61 - TRENCH_BAR_WIDTH_METERS / 2,
      0,
      TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
    ),
    new Translation3d(
      4.61 - TRENCH_BAR_WIDTH_METERS / 2,
      FIELD_WIDTH_METERS - 1.57,
      TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
    ),
    new Translation3d(
      FIELD_LENGTH_METERS - 4.61 - TRENCH_BAR_WIDTH_METERS / 2,
      0,
      TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
    ),
    new Translation3d(
      FIELD_LENGTH_METERS - 4.61 - TRENCH_BAR_WIDTH_METERS / 2,
      FIELD_WIDTH_METERS - 1.57,
      TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
    ),
  };

  protected static final Translation3d[] FIELD_XZ_LINE_ENDS = {
    new Translation3d(FIELD_LENGTH_METERS, FIELD_WIDTH_METERS, 0),
    new Translation3d(4.61, FIELD_WIDTH_METERS / 2 - 0.60, 0.165),
    new Translation3d(4.61, FIELD_WIDTH_METERS - 1.57, 0.165),
    new Translation3d(5.18, FIELD_WIDTH_METERS / 2 - 0.60, 0),
    new Translation3d(5.18, FIELD_WIDTH_METERS - 1.57, 0),
    new Translation3d(FIELD_LENGTH_METERS - 4.61, FIELD_WIDTH_METERS / 2 - 0.60, 0.165),
    new Translation3d(FIELD_LENGTH_METERS - 4.61, FIELD_WIDTH_METERS - 1.57, 0.165),
    new Translation3d(FIELD_LENGTH_METERS - 3.96, FIELD_WIDTH_METERS / 2 - 0.60, 0),
    new Translation3d(FIELD_LENGTH_METERS - 3.96, FIELD_WIDTH_METERS - 1.57, 0),
    new Translation3d(
      5.18,
      TRENCH_WIDTH_METERS + TRENCH_BLOCK_WIDTH_METERS,
      TRENCH_HEIGHT_METERS
    ),
    new Translation3d(
      5.18,
      FIELD_WIDTH_METERS - 1.57 + TRENCH_BLOCK_WIDTH_METERS,
      TRENCH_HEIGHT_METERS
    ),
    new Translation3d(
      FIELD_LENGTH_METERS - 3.96,
      TRENCH_WIDTH_METERS + TRENCH_BLOCK_WIDTH_METERS,
      TRENCH_HEIGHT_METERS
    ),
    new Translation3d(
      FIELD_LENGTH_METERS - 3.96,
      FIELD_WIDTH_METERS - 1.57 + TRENCH_BLOCK_WIDTH_METERS,
      TRENCH_HEIGHT_METERS
    ),
    new Translation3d(
      4.61 + TRENCH_BAR_WIDTH_METERS / 2,
      TRENCH_WIDTH_METERS + TRENCH_BLOCK_WIDTH_METERS,
      TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
    ),
    new Translation3d(
      4.61 + TRENCH_BAR_WIDTH_METERS / 2,
      FIELD_WIDTH_METERS,
      TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
    ),
    new Translation3d(
      FIELD_LENGTH_METERS - 4.61 + TRENCH_BAR_WIDTH_METERS / 2,
      TRENCH_WIDTH_METERS + TRENCH_BLOCK_WIDTH_METERS,
      TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
    ),
    new Translation3d(
      FIELD_LENGTH_METERS - 4.61 + TRENCH_BAR_WIDTH_METERS / 2,
      FIELD_WIDTH_METERS,
      TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
    ),
  };

  /** One fuel. Position is in meters and velocity in meters per second. */
  protected static class Fuel {

    protected Translation3d m_position;
    protected Translation3d m_velocity;

    protected Fuel(Translation3d position, Translation3d velocity) {
      m_position = position;
      m_velocity = velocity;
    }

    protected Fuel(Translation3d position) {
      this(position, new Translation3d());
    }

    protected void update(boolean simulateAirResistance, int subticks) {
      m_position = m_position.plus(m_velocity.times(PERIOD_SECONDS / subticks));
      if (m_position.getZ() > FUEL_RADIUS_METERS) {
        Translation3d gravityForce = GRAVITY.times(FUEL_MASS_KILOGRAMS);
        Translation3d dragForce = new Translation3d();

        if (simulateAirResistance) {
          double speedMetersPerSecond = m_velocity.getNorm();
          if (speedMetersPerSecond > 1e-6) {
            dragForce = m_velocity.times(
              -DRAG_FORCE_FACTOR_KILOGRAMS_PER_METER * speedMetersPerSecond
            );
          }
        }

        Translation3d acceleration = gravityForce.plus(dragForce).div(FUEL_MASS_KILOGRAMS);
        m_velocity = m_velocity.plus(acceleration.times(PERIOD_SECONDS / subticks));
      }
      // Resting on the ground: stop bouncing and apply rolling friction.
      if (Math.abs(m_velocity.getZ()) < 0.05 && m_position.getZ() <= FUEL_RADIUS_METERS + 0.03) {
        m_velocity = new Translation3d(m_velocity.getX(), m_velocity.getY(), 0);
        m_velocity = m_velocity.times(1 - (FRICTION_PER_SECOND * PERIOD_SECONDS) / subticks);
      }
      handleFieldCollisions(subticks);
    }

    protected void handleXZLineCollision(Translation3d lineStart, Translation3d lineEnd) {
      if (m_position.getY() < lineStart.getY() || m_position.getY() > lineEnd.getY()) return;

      // Work in the XZ plane.
      Translation2d start2d = new Translation2d(lineStart.getX(), lineStart.getZ());
      Translation2d end2d = new Translation2d(lineEnd.getX(), lineEnd.getZ());
      Translation2d position2d = new Translation2d(m_position.getX(), m_position.getZ());
      Translation2d lineVector = end2d.minus(start2d);

      // Project the fuel onto the line to find the closest point on it.
      Translation2d projected = start2d.plus(
        lineVector.times(position2d.minus(start2d).dot(lineVector) / lineVector.getSquaredNorm())
      );

      if (
        projected.getDistance(start2d) + projected.getDistance(end2d) > lineVector.getNorm()
      ) return; // the closest point is past an end of the segment
      double distanceMeters = position2d.getDistance(projected);
      if (distanceMeters > FUEL_RADIUS_METERS) return;

      Translation3d normal = new Translation3d(-lineVector.getY(), 0, lineVector.getX()).div(
        lineVector.getNorm()
      );

      m_position = m_position.plus(normal.times(FUEL_RADIUS_METERS - distanceMeters));
      if (m_velocity.dot(normal) > 0) return; // already moving away from the line
      m_velocity = m_velocity.minus(normal.times((1 + FIELD_COR) * m_velocity.dot(normal)));
    }

    protected void handleFieldCollisions(int subticks) {
      for (int i = 0; i < FIELD_XZ_LINE_STARTS.length; i++) {
        handleXZLineCollision(FIELD_XZ_LINE_STARTS[i], FIELD_XZ_LINE_ENDS[i]);
      }

      // Field walls
      if (m_position.getX() < FUEL_RADIUS_METERS && m_velocity.getX() < 0) {
        m_position = m_position.plus(
          new Translation3d(FUEL_RADIUS_METERS - m_position.getX(), 0, 0)
        );
        m_velocity = m_velocity.plus(
          new Translation3d(-(1 + FIELD_COR) * m_velocity.getX(), 0, 0)
        );
      } else if (
        m_position.getX() > FIELD_LENGTH_METERS - FUEL_RADIUS_METERS && m_velocity.getX() > 0
      ) {
        m_position = m_position.plus(
          new Translation3d(FIELD_LENGTH_METERS - FUEL_RADIUS_METERS - m_position.getX(), 0, 0)
        );
        m_velocity = m_velocity.plus(
          new Translation3d(-(1 + FIELD_COR) * m_velocity.getX(), 0, 0)
        );
      }

      if (m_position.getY() < FUEL_RADIUS_METERS && m_velocity.getY() < 0) {
        m_position = m_position.plus(
          new Translation3d(0, FUEL_RADIUS_METERS - m_position.getY(), 0)
        );
        m_velocity = m_velocity.plus(
          new Translation3d(0, -(1 + FIELD_COR) * m_velocity.getY(), 0)
        );
      } else if (
        m_position.getY() > FIELD_WIDTH_METERS - FUEL_RADIUS_METERS && m_velocity.getY() > 0
      ) {
        m_position = m_position.plus(
          new Translation3d(0, FIELD_WIDTH_METERS - FUEL_RADIUS_METERS - m_position.getY(), 0)
        );
        m_velocity = m_velocity.plus(
          new Translation3d(0, -(1 + FIELD_COR) * m_velocity.getY(), 0)
        );
      }

      handleHubCollisions(Hub.BLUE_HUB, subticks);
      handleHubCollisions(Hub.RED_HUB, subticks);

      handleTrenchCollisions();
    }

    protected void handleHubCollisions(Hub hub, int subticks) {
      hub.handleHubInteraction(this, subticks);
      hub.fuelCollideSide(this);

      double netCollisionMeters = hub.fuelHitNet(this);
      if (netCollisionMeters != 0) {
        m_position = m_position.plus(new Translation3d(netCollisionMeters, 0, 0));
        m_velocity = new Translation3d(
          -m_velocity.getX() * NET_COR,
          m_velocity.getY() * NET_COR,
          m_velocity.getZ()
        );
      }
    }

    protected void handleTrenchCollisions() {
      fuelCollideRectangle(
        this,
        new Translation3d(3.96, TRENCH_WIDTH_METERS, 0),
        new Translation3d(
          5.18,
          TRENCH_WIDTH_METERS + TRENCH_BLOCK_WIDTH_METERS,
          TRENCH_HEIGHT_METERS
        )
      );
      fuelCollideRectangle(
        this,
        new Translation3d(3.96, FIELD_WIDTH_METERS - 1.57, 0),
        new Translation3d(
          5.18,
          FIELD_WIDTH_METERS - 1.57 + TRENCH_BLOCK_WIDTH_METERS,
          TRENCH_HEIGHT_METERS
        )
      );
      fuelCollideRectangle(
        this,
        new Translation3d(FIELD_LENGTH_METERS - 5.18, TRENCH_WIDTH_METERS, 0),
        new Translation3d(
          FIELD_LENGTH_METERS - 3.96,
          TRENCH_WIDTH_METERS + TRENCH_BLOCK_WIDTH_METERS,
          TRENCH_HEIGHT_METERS
        )
      );
      fuelCollideRectangle(
        this,
        new Translation3d(FIELD_LENGTH_METERS - 5.18, FIELD_WIDTH_METERS - 1.57, 0),
        new Translation3d(
          FIELD_LENGTH_METERS - 3.96,
          FIELD_WIDTH_METERS - 1.57 + TRENCH_BLOCK_WIDTH_METERS,
          TRENCH_HEIGHT_METERS
        )
      );
      fuelCollideRectangle(
        this,
        new Translation3d(4.61 - TRENCH_BAR_WIDTH_METERS / 2, 0, TRENCH_HEIGHT_METERS),
        new Translation3d(
          4.61 + TRENCH_BAR_WIDTH_METERS / 2,
          TRENCH_WIDTH_METERS + TRENCH_BLOCK_WIDTH_METERS,
          TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
        )
      );
      fuelCollideRectangle(
        this,
        new Translation3d(
          4.61 - TRENCH_BAR_WIDTH_METERS / 2,
          FIELD_WIDTH_METERS - 1.57,
          TRENCH_HEIGHT_METERS
        ),
        new Translation3d(
          4.61 + TRENCH_BAR_WIDTH_METERS / 2,
          FIELD_WIDTH_METERS,
          TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
        )
      );
      fuelCollideRectangle(
        this,
        new Translation3d(
          FIELD_LENGTH_METERS - 4.61 - TRENCH_BAR_WIDTH_METERS / 2,
          0,
          TRENCH_HEIGHT_METERS
        ),
        new Translation3d(
          FIELD_LENGTH_METERS - 4.61 + TRENCH_BAR_WIDTH_METERS / 2,
          TRENCH_WIDTH_METERS + TRENCH_BLOCK_WIDTH_METERS,
          TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
        )
      );
      fuelCollideRectangle(
        this,
        new Translation3d(
          FIELD_LENGTH_METERS - 4.61 - TRENCH_BAR_WIDTH_METERS / 2,
          FIELD_WIDTH_METERS - 1.57,
          TRENCH_HEIGHT_METERS
        ),
        new Translation3d(
          FIELD_LENGTH_METERS - 4.61 + TRENCH_BAR_WIDTH_METERS / 2,
          FIELD_WIDTH_METERS,
          TRENCH_HEIGHT_METERS + TRENCH_BAR_HEIGHT_METERS
        )
      );
    }

    /** Adds a change in velocity (meters per second). */
    protected void addImpulse(Translation3d impulse) {
      m_velocity = m_velocity.plus(impulse);
    }
  }

  protected static void handleFuelCollision(Fuel a, Fuel b) {
    Translation3d normal = a.m_position.minus(b.m_position);
    double distanceMeters = normal.getNorm();
    if (distanceMeters == 0) {
      normal = new Translation3d(1, 0, 0);
      distanceMeters = 1;
    }
    normal = normal.div(distanceMeters);
    double impulseMetersPerSecond =
      0.5 * (1 + FUEL_COR) * (b.m_velocity.minus(a.m_velocity).dot(normal));
    double overlapMeters = FUEL_RADIUS_METERS * 2 - distanceMeters;
    a.m_position = a.m_position.plus(normal.times(overlapMeters / 2));
    b.m_position = b.m_position.minus(normal.times(overlapMeters / 2));
    a.addImpulse(normal.times(impulseMetersPerSecond));
    b.addImpulse(normal.times(-impulseMetersPerSecond));
  }

  // Fuel-fuel collisions only check neighboring grid cells instead of every pair.
  protected static final double CELL_SIZE_METERS = 0.25;
  protected static final int GRID_COLS = (int) Math.ceil(FIELD_LENGTH_METERS / CELL_SIZE_METERS);
  protected static final int GRID_ROWS = (int) Math.ceil(FIELD_WIDTH_METERS / CELL_SIZE_METERS);

  @SuppressWarnings("unchecked")
  protected final ArrayList<Fuel>[][] m_grid = new ArrayList[GRID_COLS][GRID_ROWS];

  private final ArrayList<ArrayList<Fuel>> m_activeCells = new ArrayList<>();

  protected void handleFuelCollisions(ArrayList<Fuel> fuels) {
    for (ArrayList<Fuel> cell : m_activeCells) {
      cell.clear();
    }
    m_activeCells.clear();

    for (Fuel fuel : fuels) {
      int col = (int) (fuel.m_position.getX() / CELL_SIZE_METERS);
      int row = (int) (fuel.m_position.getY() / CELL_SIZE_METERS);

      if (col >= 0 && col < GRID_COLS && row >= 0 && row < GRID_ROWS) {
        m_grid[col][row].add(fuel);
        if (m_grid[col][row].size() == 1) {
          m_activeCells.add(m_grid[col][row]);
        }
      }
    }

    for (Fuel fuel : fuels) {
      int col = (int) (fuel.m_position.getX() / CELL_SIZE_METERS);
      int row = (int) (fuel.m_position.getY() / CELL_SIZE_METERS);

      for (int i = col - 1; i <= col + 1; i++) {
        for (int j = row - 1; j <= row + 1; j++) {
          if (i >= 0 && i < GRID_COLS && j >= 0 && j < GRID_ROWS) {
            for (Fuel other : m_grid[i][j]) {
              if (
                fuel != other &&
                fuel.m_position.getDistance(other.m_position) < FUEL_RADIUS_METERS * 2
              ) {
                // Handle each pair once.
                if (fuel.hashCode() < other.hashCode()) {
                  handleFuelCollision(fuel, other);
                }
              }
            }
          }
        }
      }
    }
  }

  protected final ArrayList<Fuel> m_fuels = new ArrayList<>();
  protected boolean m_isRunning = false;
  protected boolean m_simulateAirResistance = false;
  protected Supplier<Pose2d> m_robotPoseSupplier = null;
  protected Supplier<ChassisVelocities> m_robotFieldSpeedsSupplier = null;
  protected double m_robotWidthMeters; // along the robot's y axis
  protected double m_robotLengthMeters; // along the robot's x axis
  protected double m_bumperHeightMeters;
  protected final ArrayList<SimIntake> m_intakes = new ArrayList<>();
  protected int m_subticks = 5;
  protected Frequency m_loggingFrequency = Hertz.of(10);
  protected final Timer m_loggingTimer = new Timer();
  protected final TelemetryTable m_telemetry;

  /** @param tableName telemetry table the fuel positions are logged to */
  public FuelSim(String tableName) {
    for (int i = 0; i < GRID_COLS; i++) {
      for (int j = 0; j < GRID_ROWS; j++) {
        m_grid[i][j] = new ArrayList<Fuel>();
      }
    }
    m_telemetry = Telemetry.getTable(tableName);
  }

  public FuelSim() {
    this("FuelSim");
  }

  public void clearFuel() {
    m_fuels.clear();
  }

  /** Spawns fuel in the neutral zone and the depots. */
  public void spawnStartingFuel() {
    Translation3d center = new Translation3d(
      FIELD_LENGTH_METERS / 2,
      FIELD_WIDTH_METERS / 2,
      FUEL_RADIUS_METERS
    );
    for (int i = 0; i < 15; i++) {
      for (int j = 0; j < 6; j++) {
        m_fuels.add(
          new Fuel(center.plus(new Translation3d(0.076 + 0.152 * j, 0.0254 + 0.076 + 0.152 * i, 0)))
        );
        m_fuels.add(
          new Fuel(
            center.plus(new Translation3d(-0.076 - 0.152 * j, 0.0254 + 0.076 + 0.152 * i, 0))
          )
        );
        m_fuels.add(
          new Fuel(
            center.plus(new Translation3d(0.076 + 0.152 * j, -0.0254 - 0.076 - 0.152 * i, 0))
          )
        );
        m_fuels.add(
          new Fuel(
            center.plus(new Translation3d(-0.076 - 0.152 * j, -0.0254 - 0.076 - 0.152 * i, 0))
          )
        );
      }
    }

    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 4; j++) {
        m_fuels.add(
          new Fuel(new Translation3d(0.076 + 0.152 * j, 5.95 + 0.076 + 0.152 * i, FUEL_RADIUS_METERS))
        );
        m_fuels.add(
          new Fuel(new Translation3d(0.076 + 0.152 * j, 5.95 - 0.076 - 0.152 * i, FUEL_RADIUS_METERS))
        );
        m_fuels.add(
          new Fuel(
            new Translation3d(
              FIELD_LENGTH_METERS - 0.076 - 0.152 * j,
              2.09 + 0.076 + 0.152 * i,
              FUEL_RADIUS_METERS
            )
          )
        );
        m_fuels.add(
          new Fuel(
            new Translation3d(
              FIELD_LENGTH_METERS - 0.076 - 0.152 * j,
              2.09 - 0.076 - 0.152 * i,
              FUEL_RADIUS_METERS
            )
          )
        );
      }
    }
  }

  public void logFuels() {
    m_telemetry.log(
      "fuelPositions",
      m_fuels.stream().map(fuel -> fuel.m_position).toArray(Translation3d[]::new),
      Translation3d.struct
    );
  }

  /** Starts the simulation. {@link #updateSim()} must still be called every loop. */
  public void start() {
    m_isRunning = true;
    m_loggingTimer.restart();
  }

  public void stop() {
    m_isRunning = false;
    m_loggingTimer.stop();
  }

  public void enableAirResistance() {
    m_simulateAirResistance = true;
  }

  /** Sets the number of physics steps per 20 ms loop (default 5). */
  public void setSubticks(int subticks) {
    m_subticks = subticks;
  }

  /** Logging every fuel every loop slows AdvantageScope down, so it is rate-limited. */
  public void setLoggingFrequency(Frequency loggingFrequency) {
    m_loggingFrequency = loggingFrequency;
  }

  /**
   * @param width left to right (robot y axis)
   * @param length front to back (robot x axis)
   * @param bumperHeight from the ground
   * @param fieldSpeedsSupplier field-relative robot velocity
   */
  public void registerRobot(
    Distance width,
    Distance length,
    Distance bumperHeight,
    Supplier<Pose2d> poseSupplier,
    Supplier<ChassisVelocities> fieldSpeedsSupplier
  ) {
    m_robotPoseSupplier = poseSupplier;
    m_robotFieldSpeedsSupplier = fieldSpeedsSupplier;
    m_robotWidthMeters = width.in(Meters);
    m_robotLengthMeters = length.in(Meters);
    m_bumperHeightMeters = bumperHeight.in(Meters);
  }

  /** Call every loop. Does nothing while stopped. */
  public void updateSim() {
    if (!m_isRunning) return;

    stepSim();
  }

  /** Runs the simulation forward one 20 ms loop. */
  public void stepSim() {
    for (int i = 0; i < m_subticks; i++) {
      for (Fuel fuel : m_fuels) {
        fuel.update(m_simulateAirResistance, m_subticks);
      }

      handleFuelCollisions(m_fuels);

      if (m_robotPoseSupplier != null) {
        handleRobotCollisions(m_fuels);
        handleIntakes(m_fuels);
      }
    }

    if (m_loggingTimer.advanceIfElapsed(m_loggingFrequency.asPeriod().in(Seconds))) {
      logFuels();
    }
  }

  /**
   * @param position meters
   * @param velocity meters per second
   */
  public void spawnFuel(Translation3d position, Translation3d velocity) {
    m_fuels.add(new Fuel(position, velocity));
  }

  /**
   * Launches a fuel from the robot, adding the robot's own velocity.
   *
   * @param hoodAngle 0 is horizontal, 90 degrees is straight up
   * @param turretYaw robot-relative
   * @param launchHeight must be above the bumpers, or the fuel immediately hits the robot
   * @throws IllegalStateException if no robot is registered
   */
  public void launchFuel(
    LinearVelocity launchVelocity,
    Angle hoodAngle,
    Angle turretYaw,
    Distance launchHeight
  ) {
    if (m_robotPoseSupplier == null || m_robotFieldSpeedsSupplier == null) {
      throw new IllegalStateException("Robot must be registered before launching fuel.");
    }

    Pose3d launchPose = new Pose3d(m_robotPoseSupplier.get()).plus(
      new Transform3d(new Translation3d(Meters.zero(), Meters.zero(), launchHeight), Rotation3d.ZERO)
    );
    ChassisVelocities fieldSpeeds = m_robotFieldSpeedsSupplier.get();

    double horizontalVelocityMetersPerSecond =
      Math.cos(hoodAngle.in(Radians)) * launchVelocity.in(MetersPerSecond);
    double verticalVelocityMetersPerSecond =
      Math.sin(hoodAngle.in(Radians)) * launchVelocity.in(MetersPerSecond);
    double yawRadians = turretYaw.plus(launchPose.getRotation().getMeasureZ()).in(Radians);
    double xVelocityMetersPerSecond =
      horizontalVelocityMetersPerSecond * Math.cos(yawRadians) + fieldSpeeds.vx;
    double yVelocityMetersPerSecond =
      horizontalVelocityMetersPerSecond * Math.sin(yawRadians) + fieldSpeeds.vy;

    spawnFuel(
      launchPose.getTranslation(),
      new Translation3d(
        xVelocityMetersPerSecond,
        yVelocityMetersPerSecond,
        verticalVelocityMetersPerSecond
      )
    );
  }

  protected void handleRobotCollision(Fuel fuel, Pose2d robot, Translation2d robotVelocity) {
    Translation2d relativePosition = new Pose2d(fuel.m_position.toTranslation2d(), Rotation2d.ZERO)
      .relativeTo(robot)
      .getTranslation();

    if (fuel.m_position.getZ() > m_bumperHeightMeters) return;
    double distanceToBottomMeters =
      -FUEL_RADIUS_METERS - m_robotLengthMeters / 2 - relativePosition.getX();
    double distanceToTopMeters =
      -FUEL_RADIUS_METERS - m_robotLengthMeters / 2 + relativePosition.getX();
    double distanceToRightMeters =
      -FUEL_RADIUS_METERS - m_robotWidthMeters / 2 - relativePosition.getY();
    double distanceToLeftMeters =
      -FUEL_RADIUS_METERS - m_robotWidthMeters / 2 + relativePosition.getY();

    if (
      distanceToBottomMeters > 0 ||
      distanceToTopMeters > 0 ||
      distanceToRightMeters > 0 ||
      distanceToLeftMeters > 0
    ) return; // not inside the robot

    // Push the fuel out through the nearest side.
    Translation2d positionOffset;
    if (
      distanceToBottomMeters >= distanceToTopMeters &&
      distanceToBottomMeters >= distanceToRightMeters &&
      distanceToBottomMeters >= distanceToLeftMeters
    ) {
      positionOffset = new Translation2d(distanceToBottomMeters, 0);
    } else if (
      distanceToTopMeters >= distanceToBottomMeters &&
      distanceToTopMeters >= distanceToRightMeters &&
      distanceToTopMeters >= distanceToLeftMeters
    ) {
      positionOffset = new Translation2d(-distanceToTopMeters, 0);
    } else if (
      distanceToRightMeters >= distanceToBottomMeters &&
      distanceToRightMeters >= distanceToTopMeters &&
      distanceToRightMeters >= distanceToLeftMeters
    ) {
      positionOffset = new Translation2d(0, distanceToRightMeters);
    } else {
      positionOffset = new Translation2d(0, -distanceToLeftMeters);
    }

    positionOffset = positionOffset.rotateBy(robot.getRotation());
    fuel.m_position = fuel.m_position.plus(new Translation3d(positionOffset));
    Translation2d normal = positionOffset.div(positionOffset.getNorm());
    if (fuel.m_velocity.toTranslation2d().dot(normal) < 0) {
      fuel.addImpulse(
        new Translation3d(
          normal.times(-fuel.m_velocity.toTranslation2d().dot(normal) * (1 + ROBOT_COR))
        )
      );
    }
    if (robotVelocity.dot(normal) > 0) {
      fuel.addImpulse(new Translation3d(normal.times(robotVelocity.dot(normal))));
    }
  }

  protected void handleRobotCollisions(ArrayList<Fuel> fuels) {
    Pose2d robot = m_robotPoseSupplier.get();
    ChassisVelocities speeds = m_robotFieldSpeedsSupplier.get();
    Translation2d robotVelocity = new Translation2d(speeds.vx, speeds.vy);

    for (Fuel fuel : fuels) {
      handleRobotCollision(fuel, robot, robotVelocity);
    }
  }

  protected void handleIntakes(ArrayList<Fuel> fuels) {
    Pose2d robot = m_robotPoseSupplier.get();
    for (SimIntake intake : m_intakes) {
      for (int i = 0; i < fuels.size(); i++) {
        if (intake.shouldIntake(fuels.get(i), robot)) {
          fuels.remove(i);
          i--;
        }
      }
    }
  }

  /** Bounces a fuel off an axis-aligned box (corners in meters). */
  protected static void fuelCollideRectangle(Fuel fuel, Translation3d start, Translation3d end) {
    if (
      fuel.m_position.getZ() > end.getZ() + FUEL_RADIUS_METERS ||
      fuel.m_position.getZ() < start.getZ() - FUEL_RADIUS_METERS
    ) return;
    double distanceToLeftMeters = start.getX() - FUEL_RADIUS_METERS - fuel.m_position.getX();
    double distanceToRightMeters = fuel.m_position.getX() - end.getX() - FUEL_RADIUS_METERS;
    double distanceToTopMeters = fuel.m_position.getY() - end.getY() - FUEL_RADIUS_METERS;
    double distanceToBottomMeters = start.getY() - FUEL_RADIUS_METERS - fuel.m_position.getY();

    if (
      distanceToLeftMeters > 0 ||
      distanceToRightMeters > 0 ||
      distanceToTopMeters > 0 ||
      distanceToBottomMeters > 0
    ) return; // not inside the box

    // Push the fuel out through the nearest side.
    Translation2d collision;
    if (
      fuel.m_position.getX() < start.getX() ||
      (distanceToLeftMeters >= distanceToRightMeters &&
        distanceToLeftMeters >= distanceToTopMeters &&
        distanceToLeftMeters >= distanceToBottomMeters)
    ) {
      collision = new Translation2d(distanceToLeftMeters, 0);
    } else if (
      fuel.m_position.getX() >= end.getX() ||
      (distanceToRightMeters >= distanceToLeftMeters &&
        distanceToRightMeters >= distanceToTopMeters &&
        distanceToRightMeters >= distanceToBottomMeters)
    ) {
      collision = new Translation2d(-distanceToRightMeters, 0);
    } else if (
      fuel.m_position.getY() > end.getY() ||
      (distanceToTopMeters >= distanceToLeftMeters &&
        distanceToTopMeters >= distanceToRightMeters &&
        distanceToTopMeters >= distanceToBottomMeters)
    ) {
      collision = new Translation2d(0, -distanceToTopMeters);
    } else {
      collision = new Translation2d(0, distanceToBottomMeters);
    }

    if (collision.getX() != 0) {
      fuel.m_position = fuel.m_position.plus(new Translation3d(collision));
      fuel.m_velocity = fuel.m_velocity.plus(
        new Translation3d(-(1 + FIELD_COR) * fuel.m_velocity.getX(), 0, 0)
      );
    } else if (collision.getY() != 0) {
      fuel.m_position = fuel.m_position.plus(new Translation3d(collision));
      fuel.m_velocity = fuel.m_velocity.plus(
        new Translation3d(0, -(1 + FIELD_COR) * fuel.m_velocity.getY(), 0)
      );
    }
  }

  /**
   * Adds an intake: fuel inside the robot-relative box is removed while {@code ableToIntake} is
   * true, and {@code intakeCallback} runs for each one.
   */
  public void registerIntake(
    Distance xMin,
    Distance xMax,
    Distance yMin,
    Distance yMax,
    BooleanSupplier ableToIntake,
    Runnable intakeCallback
  ) {
    m_intakes.add(new SimIntake(xMin, xMax, yMin, yMax, ableToIntake, intakeCallback));
  }

  public static class Hub {

    public static final Hub BLUE_HUB = new Hub(
      new Translation2d(4.61, FIELD_WIDTH_METERS / 2),
      new Translation3d(5.3, FIELD_WIDTH_METERS / 2, 0.89),
      1
    );
    public static final Hub RED_HUB = new Hub(
      new Translation2d(FIELD_LENGTH_METERS - 4.61, FIELD_WIDTH_METERS / 2),
      new Translation3d(FIELD_LENGTH_METERS - 5.3, FIELD_WIDTH_METERS / 2, 0.89),
      -1
    );

    protected static final double ENTRY_HEIGHT_METERS = 1.83;
    protected static final double ENTRY_RADIUS_METERS = 0.56;

    protected static final double SIDE_METERS = 1.2;

    protected static final double NET_HEIGHT_MAX_METERS = 3.057;
    protected static final double NET_HEIGHT_MIN_METERS = 1.5;
    protected static final double NET_OFFSET_METERS = SIDE_METERS / 2 + 0.261;
    protected static final double NET_WIDTH_METERS = 1.484;

    protected final Translation2d m_center;
    protected final Translation3d m_exit;
    // +1 for the blue hub, -1 for red: scored fuel comes out toward the neutral zone.
    protected final int m_exitVelocityXMultiplier;

    protected int m_score = 0;

    protected Hub(Translation2d center, Translation3d exit, int exitVelocityXMultiplier) {
      m_center = center;
      m_exit = exit;
      m_exitVelocityXMultiplier = exitVelocityXMultiplier;
    }

    protected void handleHubInteraction(Fuel fuel, int subticks) {
      if (didFuelScore(fuel, subticks)) {
        fuel.m_position = m_exit;
        fuel.m_velocity = getDispersalVelocity();
        m_score++;
      }
    }

    // Scored if it crossed down through the entry height this step, inside the entry radius.
    protected boolean didFuelScore(Fuel fuel, int subticks) {
      return (
        fuel.m_position.toTranslation2d().getDistance(m_center) <= ENTRY_RADIUS_METERS &&
        fuel.m_position.getZ() <= ENTRY_HEIGHT_METERS &&
        fuel.m_position.minus(fuel.m_velocity.times(PERIOD_SECONDS / subticks)).getZ() >
        ENTRY_HEIGHT_METERS
      );
    }

    protected Translation3d getDispersalVelocity() {
      return new Translation3d(
        m_exitVelocityXMultiplier * (Math.random() + 0.1) * 1.5,
        Math.random() * 2 - 1,
        0
      );
    }

    public void resetScore() {
      m_score = 0;
    }

    public int getScore() {
      return m_score;
    }

    protected void fuelCollideSide(Fuel fuel) {
      fuelCollideRectangle(
        fuel,
        new Translation3d(m_center.getX() - SIDE_METERS / 2, m_center.getY() - SIDE_METERS / 2, 0),
        new Translation3d(
          m_center.getX() + SIDE_METERS / 2,
          m_center.getY() + SIDE_METERS / 2,
          ENTRY_HEIGHT_METERS - 0.1
        )
      );
    }

    /** @return how far to push the fuel in x to get it out of the net, in meters (0 if clear) */
    protected double fuelHitNet(Fuel fuel) {
      if (
        fuel.m_position.getZ() > NET_HEIGHT_MAX_METERS ||
        fuel.m_position.getZ() < NET_HEIGHT_MIN_METERS
      ) return 0;
      if (
        fuel.m_position.getY() > m_center.getY() + NET_WIDTH_METERS / 2 ||
        fuel.m_position.getY() < m_center.getY() - NET_WIDTH_METERS / 2
      ) return 0;
      double netXMeters = m_center.getX() + NET_OFFSET_METERS * m_exitVelocityXMultiplier;
      if (fuel.m_position.getX() > netXMeters) {
        return Math.max(0, netXMeters - (fuel.m_position.getX() - FUEL_RADIUS_METERS));
      } else {
        return Math.min(0, netXMeters - (fuel.m_position.getX() + FUEL_RADIUS_METERS));
      }
    }
  }

  protected class SimIntake {

    private final double m_xMinMeters;
    private final double m_xMaxMeters;
    private final double m_yMinMeters;
    private final double m_yMaxMeters;
    private final BooleanSupplier m_ableToIntake;
    private final Runnable m_callback;

    protected SimIntake(
      Distance xMin,
      Distance xMax,
      Distance yMin,
      Distance yMax,
      BooleanSupplier ableToIntake,
      Runnable intakeCallback
    ) {
      m_xMinMeters = xMin.in(Meters);
      m_xMaxMeters = xMax.in(Meters);
      m_yMinMeters = yMin.in(Meters);
      m_yMaxMeters = yMax.in(Meters);
      m_ableToIntake = ableToIntake;
      m_callback = intakeCallback;
    }

    protected boolean shouldIntake(Fuel fuel, Pose2d robotPose) {
      if (!m_ableToIntake.getAsBoolean() || fuel.m_position.getZ() > m_bumperHeightMeters) {
        return false;
      }

      Translation2d fuelRelativePosition = new Pose2d(
        fuel.m_position.toTranslation2d(),
        Rotation2d.ZERO
      )
        .relativeTo(robotPose)
        .getTranslation();

      boolean isInside =
        fuelRelativePosition.getX() >= m_xMinMeters &&
        fuelRelativePosition.getX() <= m_xMaxMeters &&
        fuelRelativePosition.getY() >= m_yMinMeters &&
        fuelRelativePosition.getY() <= m_yMaxMeters;
      if (isInside) {
        m_callback.run();
      }
      return isInside;
    }
  }
}
