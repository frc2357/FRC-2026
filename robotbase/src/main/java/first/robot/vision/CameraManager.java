package first.robot.vision;

import first.robot.mechanisms.swerve.Swerve;
import first.robot.vision.CameraInterface.SwervePoseEstimate;
import first.robot.vision.VisionConstants.LimelightCameras;
import first.robot.vision.VisionConstants.PhotonVisionCameras;
import java.util.Optional;
import java.util.function.Consumer;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

/** Owns the cameras. Not a mechanism: Robot.robotPeriodic() updates it before Scheduler.run(). */
public class CameraManager {

  private final LimelightCamera m_limelightShooter;

  // Stubs until a compatible PhotonLib ships (U19).
  private final PhotonVisionCamera m_photonBackLeft = new PhotonVisionCamera(
    PhotonVisionCameras.BackLeftCam.NAME,
    PhotonVisionCameras.BackLeftCam.ROBOT_TO_CAM_TRANSFORM,
    PhotonVisionCameras.BackLeftCam.SINGLE_TAG_STD_DEVS,
    PhotonVisionCameras.BackLeftCam.MULTI_TAG_STD_DEVS
  );
  private final PhotonVisionCamera m_photonBackRight = new PhotonVisionCamera(
    PhotonVisionCameras.BackRightCam.NAME,
    PhotonVisionCameras.BackRightCam.ROBOT_TO_CAM_TRANSFORM,
    PhotonVisionCameras.BackRightCam.SINGLE_TAG_STD_DEVS,
    PhotonVisionCameras.BackRightCam.MULTI_TAG_STD_DEVS
  );

  private final CameraInterface[] m_cameras;
  private final Optional<SwervePoseEstimate>[] m_estimates;

  private final Field2d m_visionField = new Field2d();
  private final TelemetryTable m_telemetry = Telemetry.getTable("Vision");

  @SuppressWarnings("unchecked")
  public CameraManager(Swerve swerve) {
    m_limelightShooter = new LimelightCamera(
      LimelightCameras.ShooterCam.NAME,
      LimelightCameras.ShooterCam.ROBOT_TO_CAM_TRANSFORM,
      LimelightCameras.ShooterCam.TAG_STANDARD_DEVIATIONS,
      swerve
    );
    m_cameras = new CameraInterface[] { m_limelightShooter, m_photonBackLeft, m_photonBackRight };
    m_estimates = (Optional<SwervePoseEstimate>[]) new Optional<?>[m_cameras.length];
    for (int i = 0; i < m_estimates.length; i++) {
      m_estimates[i] = Optional.empty();
    }
    // Only really necessary if another pipeline was being tested in the UI beforehand
    setPipeline(VisionPipeline.MULTI_TAG_PIPELINE);
  }

  public void update() {
    for (int i = 0; i < m_cameras.length; i++) {
      m_cameras[i].updateResult();
      m_estimates[i] = m_cameras[i].getEstimateForSwerve();
    }
    addSwerveEstimates(estimate -> m_visionField.setRobotPose(estimate.pose()));
    m_telemetry.log("field", m_visionField);
  }

  public Optional<SwervePoseEstimate>[] getEstimates() {
    return m_estimates;
  }

  public void addSwerveEstimates(Consumer<SwervePoseEstimate> swerveEstimator) {
    for (Optional<SwervePoseEstimate> optionalEstimate : m_estimates) {
      optionalEstimate.ifPresent(swerveEstimator);
    }
  }

  public LimelightCamera getLimelightShooter() {
    return m_limelightShooter;
  }

  private void setPipeline(VisionPipeline pipeline) {
    for (CameraInterface camera : m_cameras) {
      camera.setPipeline(pipeline);
    }
  }
}
