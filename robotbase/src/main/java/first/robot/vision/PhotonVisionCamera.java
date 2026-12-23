package first.robot.vision;

import java.util.Optional;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * Stub (plan U19): PhotonLib has no release GradleRIO 2027.0.0-alpha-8 accepts (latest tag
 * v2027.0.0-alpha-2 declares 2027_alpha5). Keeps robotbase's constructor so CameraManager is
 * unchanged, but never produces an estimate.
 *
 * <p>TODO(vision): when a compatible PhotonLib ships, port robotbase's PhotonVisionCamera (pose
 * estimator, speed/pose filters, single/multi-tag std devs, target cache) and fix bug #3
 * ({@code isConnected()} returns the inverted flag).
 */
public class PhotonVisionCamera implements CameraInterface {

  public PhotonVisionCamera(
    String cameraName,
    Transform3d robotToCameraTransform,
    Matrix<N3, N1> singleTagStdDevs,
    Matrix<N3, N1> multiTagStdDevs
  ) {}

  @Override
  public void updateResult() {}

  @Override
  public Optional<SwervePoseEstimate> getEstimateForSwerve() {
    return Optional.empty();
  }

  @Override
  public void setPipeline(VisionPipeline pipeline) {}
}
