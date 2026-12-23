package first.robot.vision;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public final class VisionConstants {

  public static final class PhotonVisionCameras {

    public static final String LOST_CONNECTION_ERROR_MESSAGE =
      "**************LOST CONNECTION WITH ORANGE PI";
    public static final String CONNECTION_REGAINED_MESSAGE =
      "CONNECTION REGAINED WITH ORANGE PI*********";

    public static final long NAIVE_APRIL_TAG_TARGET_TIMEOUT_MILLISECONDS = 50;

    public static final double MAX_ANGLE_DEGREES = 45;

    public static final LinearVelocity MAX_ROBOT_TRANSLATION =
      MetersPerSecond.of(2);
    public static final AngularVelocity MAX_ROBOT_ROTATION =
      RadiansPerSecond.of(3);
    public static final Distance MAX_DISTANCE_FROM_ROBOT = Meters.of(0.5);

    public static final class KelpyBackLeftCam {

      public static final String NAME = "backLeft";

      // Camera flipped
      public static final Transform3d ROBOT_TO_CAM_TRANSFORM = new Transform3d(
        Inches.of(-9.516),
        Inches.of(-5.028),
        Inches.of(21.137),
        new Rotation3d(Degrees.of(0), Degrees.of(-10), Degrees.of(180))
      );

      // The standard deviations of our vision estimated poses, which affect correction rate
      // (Fake values. Experiment and determine estimation noise on an actual robot.)
      // These are the default values from PhotonVision docs. They can be tuned per camera
      // by placing the robot at several points, recording the pose estimate and recording
      // the standard deviations
      public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(
        4,
        4,
        Double.MAX_VALUE
      );
      public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(
        0.5,
        0.5,
        Double.MAX_VALUE
      );
    }

    public static final class ShooterCam {

      public static final String NAME = "shooter";

      public static final Transform3d ROBOT_TO_CAM_TRANSFORM = new Transform3d(
        Inches.of(-9.004),
        Inches.of(12.554),
        Inches.of(15.993),
        new Rotation3d(Degrees.of(10), Degrees.of(0), Degrees.of(90))
      );

      // The standard deviations of our vision estimated poses, which affect correction rate
      // (Fake values. Experiment and determine estimation noise on an actual robot.)
      // These are the default values from PhotonVision docs. They can be tuned per camera
      // by placing the robot at several points, recording the pose estimate and recording
      // the standard deviations
      public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(
        4,
        4,
        Double.MAX_VALUE
      );
      public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(
        0.5,
        0.5,
        Double.MAX_VALUE
      );
    }

    public static final class BackLeftCam {

      public static final String NAME = "backLeft";

      public static final Transform3d ROBOT_TO_CAM_TRANSFORM = new Transform3d(
        Inches.of(-14.116980),
        Inches.of(11.594771),
        Inches.of(8.689800),
        new Rotation3d(
          Degrees.of(6.964),
          Degrees.of(7.177),
          Degrees.of(135.864)
        )
      );

      // The standard deviations of our vision estimated poses, which affect correction rate
      // (Fake values. Experiment and determine estimation noise on an actual robot.)
      // These are the default values from PhotonVision docs. They can be tuned per camera
      // by placing the robot at several points, recording the pose estimate and recording
      // the standard deviations
      public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(
        4,
        4,
        Double.MAX_VALUE
      );
      public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(
        0.5,
        0.5,
        Double.MAX_VALUE
      );
    }

    public static final class BackRightCam {

      public static final String NAME = "backRight";

      public static final Transform3d ROBOT_TO_CAM_TRANSFORM = new Transform3d(
        Inches.of(-14.116980),
        Inches.of(-11.594771),
        Inches.of(8.689800),
        new Rotation3d(
          Degrees.of(-6.964),
          Degrees.of(7.177),
          Degrees.of(225.864)
        )
      );

      // The standard deviations of our vision estimated poses, which affect correction rate
      // (Fake values. Experiment and determine estimation noise on an actual robot.)
      // These are the default values from PhotonVision docs. They can be tuned per camera
      // by placing the robot at several points, recording the pose estimate and recording
      // the standard deviations
      public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(
        4,
        4,
        Double.MAX_VALUE
      );
      public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(
        0.5,
        0.5,
        Double.MAX_VALUE
      );
    }
  }

  public static final class LimelightCameras {

    public static final int DISABLED_THROTTLE_FRAMES = 100;
    public static final int ENABLED_THROTTLE_FRAMES = 0;

    public static final AngularVelocity MAX_ROBOT_ROTATION =
      DegreesPerSecond.of(360);

    public static final class ShooterCam {

      public static final String NAME = "limelight-shooter";

      //TODO: These will need modified for the new mount
      public static final Pose3d ROBOT_TO_CAM_TRANSFORM = new Pose3d(
        Inches.of(-13.589),
        Inches.of(-9.123),
        Inches.of(15.538),
        new Rotation3d(Degrees.of(0), Degrees.of(28.2), Degrees.of(90))
      );

      // The standard deviations of our vision estimated poses, which affect correction rate
      // (Fake values. Experiment and determine estimation noise on an actual robot.)
      // These are the default values from PhotonVision docs. They can be tuned per camera
      // by placing the robot at several points, recording the pose estimate and recording
      // the standard deviations
      public static final Matrix<N3, N1> TAG_STANDARD_DEVIATIONS =
        VecBuilder.fill(0.5, 0.5, Double.MAX_VALUE);
    }
  }
}
