package first.robot.vision;

import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.limelightvision.FiducialTarget;
import com.limelightvision.IMUMode;
import com.limelightvision.LEDMode;
import com.limelightvision.Limelight;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateType;
import first.robot.constants.FieldLocations;
import first.robot.mechanisms.swerve.Swerve;
import first.robot.vision.VisionConstants.LimelightCameras;
import java.util.Optional;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

/** MegaTag2 Limelight camera on LimelightLib 2 (YALL is not compatible with GradleRIO alpha-8). */
public class LimelightCamera implements CameraInterface {

  private final Limelight m_camera;
  private final Swerve m_swerve;
  private final TelemetryTable m_telemetry;

  private Optional<PoseEstimate> m_poseEstimate = Optional.empty();

  private final Matrix<N3, N1> m_tagStdDevs;
  private Matrix<N3, N1> m_currentStdDevs;

  private final Field2d m_field = new Field2d();

  public LimelightCamera(
    String cameraName,
    Pose3d robotToCameraTransform,
    Matrix<N3, N1> tagStdDevs,
    Swerve swerve
  ) {
    m_swerve = swerve;
    m_telemetry = Telemetry.getTable("Vision/" + cameraName);
    m_camera = new Limelight(cameraName, robotToCameraTransform);
    m_camera.setLEDMode(LEDMode.PIPELINE_CONTROL);
    m_camera.setPipelineIndex(VisionPipeline.MULTI_TAG_PIPELINE.getIndex());
    m_camera.setThrottle(LimelightCameras.ENABLED_THROTTLE_FRAMES);
    m_camera.setIMUMode(IMUMode.EXTERNAL_SEED_INTERNAL);

    m_tagStdDevs = tagStdDevs;
    m_currentStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
  }

  /**
   * Replaces robotbase's RobotModeTriggers bindings (plan §5.3): while disabled, throttle the camera
   * and keep seeding its internal IMU from the robot; while enabled, run full rate with the
   * internal IMU assisted by the robot's.
   *
   * <p>(In robotbase both bindings scheduled never-ending commands with no requirements, so after
   * the first disable/enable cycle both ran every loop and the "enabled" settings won even while
   * disabled. This checks the mode each loop instead.)
   */
  private void updateMode() {
    if (RobotState.isDisabled()) {
      m_camera.setThrottle(LimelightCameras.DISABLED_THROTTLE_FRAMES);
      m_camera.setIMUMode(IMUMode.EXTERNAL_SEED_INTERNAL);
    } else {
      m_camera.setThrottle(LimelightCameras.ENABLED_THROTTLE_FRAMES);
      m_camera.setIMUMode(IMUMode.INTERNAL_EXTERNAL_ASSIST);
    }
  }

  /** Sends the robot's field-relative orientation and rates (deg, deg/s) for MegaTag2. */
  private void sendRobotOrientation() {
    Rotation3d pigeonRotation = m_swerve.getRotation3d();
    Pigeon2 pigeon = m_swerve.getPigeon2();
    m_camera.setRobotOrientation(
      m_swerve.getFieldRelativePose2d().getRotation().getDegrees(),
      pigeon.getAngularVelocityZWorld().getValue().in(DegreesPerSecond),
      Math.toDegrees(pigeonRotation.getY()),
      pigeon.getAngularVelocityYWorld().getValue().in(DegreesPerSecond),
      Math.toDegrees(pigeonRotation.getX()),
      pigeon.getAngularVelocityXWorld().getValue().in(DegreesPerSecond)
    );
  }

  /** Seeds the camera's internal IMU with the robot's current orientation (used by autos). */
  public void seedGyro() {
    m_camera.setIMUMode(IMUMode.EXTERNAL_SEED_INTERNAL);
    sendRobotOrientation();
  }

  @Override
  public void updateResult() {
    updateMode();
    sendRobotOrientation();
    m_poseEstimate = Optional.empty();

    PoseEstimate visionEstimate = m_camera.getPoseEstimate(PoseEstimateType.MT2_WPIBLUE);

    // At least one fielded tag, plus LimelightLib's sanity checks (pose, timestamp, staleness).
    if (!visionEstimate.isValid()) {
      return;
    }

    if (!passesRobotSpeedFilter()) {
      return;
    }

    m_poseEstimate = Optional.of(visionEstimate);
    m_currentStdDevs = updateEstimationStdDevs(visionEstimate);
    m_field.setRobotPose(visionEstimate.pose);
    m_telemetry.log("field", m_field);
  }

  /** @return true if the robot is not rotating too fast for a reliable estimate */
  public boolean passesRobotSpeedFilter() {
    // Only positive (CCW) rotation is checked, as in robotbase.
    return (
      m_swerve.getCurrentRobotRelativeSpeeds().omega <
      LimelightCameras.MAX_ROBOT_ROTATION.in(RadiansPerSecond)
    );
  }

  /**
   * Dynamic standard deviations based on average distance to the visible tags. Based on the
   * PhotonVision example:
   * https://github.com/PhotonVision/photonvision/blob/main/photonlib-java-examples/poseest/src/main/java/frc/robot/Vision.java
   */
  private Matrix<N3, N1> updateEstimationStdDevs(PoseEstimate estimatedPose) {
    var estStdDevs = m_tagStdDevs;
    int numTags = 0;
    double avgDist = 0;

    for (FiducialTarget tgt : estimatedPose.rawFiducials) {
      var tagPose = FieldLocations.FIELD_LAYOUT.getTagPose(tgt.fiducialId);
      if (tagPose.isEmpty()) continue;
      numTags++;
      avgDist += tagPose
        .get()
        .toPose2d()
        .getTranslation()
        .getDistance(estimatedPose.pose.getTranslation());
    }

    avgDist /= numTags;
    if (avgDist > 4) {
      estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
    } else {
      estStdDevs = estStdDevs.times(1 + ((avgDist * avgDist) / 30));
    }
    return estStdDevs;
  }

  @Override
  public Optional<SwervePoseEstimate> getEstimateForSwerve() {
    return m_poseEstimate.map(est ->
      new SwervePoseEstimate(est.pose, m_currentStdDevs, est.timestampSeconds)
    );
  }

  @Override
  public void setPipeline(VisionPipeline pipeline) {
    m_camera.setPipelineIndex(pipeline.getIndex());
  }
}
