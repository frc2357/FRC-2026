package first.robot.vision;

import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public interface CameraInterface {
  void updateResult();

  Optional<SwervePoseEstimate> getEstimateForSwerve();

  void setPipeline(VisionPipeline pipeline);

  /** Estimate to add to a swerve pose estimator. {@code timestamp} is in FPGA seconds. */
  record SwervePoseEstimate(Pose2d pose, Matrix<N3, N1> stdDevs, double timestamp) {}
}
