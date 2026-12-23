package first.robot.constants;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

public final class FieldLocations {

  public static final Field FIELD_LAYOUT =
    Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

  // AprilTag related constants
  public static final int APRIL_TAG_COUNT = FIELD_LAYOUT.getTags().size();
  public static final double APRIL_TAG_WIDTH_METERS = Units.inchesToMeters(6.5);

  // Field dimensions
  public static final double FIELD_LENGTH_METERS = FIELD_LAYOUT.getFieldLength();
  public static final double FIELD_WIDTH_METERS = FIELD_LAYOUT.getFieldWidth();

  public static final Translation2d RIGHT_PASSING_POINT = new Translation2d(
    0,
    FIELD_WIDTH_METERS / 4
  );
  public static final Translation2d LEFT_PASSING_POINT = new Translation2d(
    0,
    FIELD_WIDTH_METERS - FIELD_WIDTH_METERS / 4
  );

  /** Hub related constants */
  public static class Hub {

    // Dimensions
    public static final double WIDTH_METERS = Units.inchesToMeters(47.0);
    public static final double HEIGHT_METERS = Units.inchesToMeters(72.0); // includes the catcher at the top
    public static final double INNER_WIDTH_METERS = Units.inchesToMeters(41.7);
    public static final double INNER_HEIGHT_METERS = Units.inchesToMeters(56.5);

    // Relevant reference points on alliance side
    public static final Translation2d CENTER_POINT = new Translation2d(
      FIELD_LAYOUT.getTagPose(26).get().getX() + WIDTH_METERS / 2.0,
      FIELD_WIDTH_METERS / 2.0
    );
    public static final Translation3d TOP_CENTER_POINT = new Translation3d(
      CENTER_POINT.getX(),
      CENTER_POINT.getY(),
      HEIGHT_METERS
    );
    public static final Translation3d INNER_CENTER_POINT = new Translation3d(
      CENTER_POINT.getX(),
      CENTER_POINT.getY(),
      INNER_HEIGHT_METERS
    );

    public static final Translation2d NEAR_LEFT_CORNER = new Translation2d(
      TOP_CENTER_POINT.getX() - WIDTH_METERS / 2.0,
      FIELD_WIDTH_METERS / 2.0 + WIDTH_METERS / 2.0
    );
    public static final Translation2d NEAR_RIGHT_CORNER = new Translation2d(
      TOP_CENTER_POINT.getX() - WIDTH_METERS / 2.0,
      FIELD_WIDTH_METERS / 2.0 - WIDTH_METERS / 2.0
    );
    public static final Translation2d FAR_LEFT_CORNER = new Translation2d(
      TOP_CENTER_POINT.getX() + WIDTH_METERS / 2.0,
      FIELD_WIDTH_METERS / 2.0 + WIDTH_METERS / 2.0
    );
    public static final Translation2d FAR_RIGHT_CORNER = new Translation2d(
      TOP_CENTER_POINT.getX() + WIDTH_METERS / 2.0,
      FIELD_WIDTH_METERS / 2.0 - WIDTH_METERS / 2.0
    );

    // Relevant reference points on the opposite side
    public static final Translation3d OPP_TOP_CENTER_POINT = new Translation3d(
      FIELD_LAYOUT.getTagPose(4).get().getX() + WIDTH_METERS / 2.0,
      FIELD_WIDTH_METERS / 2.0,
      HEIGHT_METERS
    );
    public static final Translation2d OPP_NEAR_LEFT_CORNER = new Translation2d(
      OPP_TOP_CENTER_POINT.getX() - WIDTH_METERS / 2.0,
      FIELD_WIDTH_METERS / 2.0 + WIDTH_METERS / 2.0
    );
    public static final Translation2d OPP_NEAR_RIGHT_CORNER = new Translation2d(
      OPP_TOP_CENTER_POINT.getX() - WIDTH_METERS / 2.0,
      FIELD_WIDTH_METERS / 2.0 - WIDTH_METERS / 2.0
    );
    public static final Translation2d OPP_FAR_LEFT_CORNER = new Translation2d(
      OPP_TOP_CENTER_POINT.getX() + WIDTH_METERS / 2.0,
      FIELD_WIDTH_METERS / 2.0 + WIDTH_METERS / 2.0
    );
    public static final Translation2d OPP_FAR_RIGHT_CORNER = new Translation2d(
      OPP_TOP_CENTER_POINT.getX() + WIDTH_METERS / 2.0,
      FIELD_WIDTH_METERS / 2.0 - WIDTH_METERS / 2.0
    );

    // Hub faces
    public static final Pose2d NEAR_FACE = FIELD_LAYOUT.getTagPose(26)
      .get()
      .toPose2d();
    public static final Pose2d FAR_FACE = FIELD_LAYOUT.getTagPose(20)
      .get()
      .toPose2d();
    public static final Pose2d RIGHT_FACE = FIELD_LAYOUT.getTagPose(18)
      .get()
      .toPose2d();
    public static final Pose2d LEFT_FACE = FIELD_LAYOUT.getTagPose(21)
      .get()
      .toPose2d();
  }

  public static class LeftBump {

    // Dimensions
    public static final double WIDTH_METERS = Units.inchesToMeters(73.0);
    public static final double HEIGHT_METERS = Units.inchesToMeters(6.513);
    public static final double DEPTH_METERS = Units.inchesToMeters(44.4);

    public static final Translation2d CENTER_POINT = new Translation2d(
      Hub.CENTER_POINT.getX(),
      Hub.CENTER_POINT.getY() + Hub.WIDTH_METERS / 2.0 + WIDTH_METERS / 2.0
    );

    // Relevant reference points on alliance side
    public static final Translation2d NEAR_LEFT_CORNER = new Translation2d(
      LinesVertical.HUB_CENTER_METERS - WIDTH_METERS / 2,
      Units.inchesToMeters(255)
    );
    public static final Translation2d NEAR_RIGHT_CORNER = Hub.NEAR_LEFT_CORNER;
    public static final Translation2d FAR_LEFT_CORNER = new Translation2d(
      LinesVertical.HUB_CENTER_METERS + WIDTH_METERS / 2,
      Units.inchesToMeters(255)
    );
    public static final Translation2d FAR_RIGHT_CORNER = Hub.FAR_LEFT_CORNER;

    // Relevant reference points on opposing side
    public static final Translation2d OPP_NEAR_LEFT_CORNER = new Translation2d(
      LinesVertical.HUB_CENTER_METERS - WIDTH_METERS / 2,
      Units.inchesToMeters(255)
    );
    public static final Translation2d OPP_NEAR_RIGHT_CORNER =
      Hub.OPP_NEAR_LEFT_CORNER;
    public static final Translation2d OPP_FAR_LEFT_CORNER = new Translation2d(
      LinesVertical.HUB_CENTER_METERS + WIDTH_METERS / 2,
      Units.inchesToMeters(255)
    );
    public static final Translation2d OPP_FAR_RIGHT_CORNER =
      Hub.OPP_FAR_LEFT_CORNER;
  }

  public static class RightBump {

    // Dimensions
    public static final double WIDTH_METERS = Units.inchesToMeters(73.0);
    public static final double HEIGHT_METERS = Units.inchesToMeters(6.513);
    public static final double DEPTH_METERS = Units.inchesToMeters(44.4);

    public static final Translation2d CENTER_POINT = new Translation2d(
      Hub.CENTER_POINT.getX(),
      Hub.CENTER_POINT.getY() - Hub.WIDTH_METERS / 2.0 - WIDTH_METERS / 2.0
    );

    // Relevant reference points on alliance side
    public static final Translation2d NEAR_LEFT_CORNER = new Translation2d(
      LinesVertical.HUB_CENTER_METERS + WIDTH_METERS / 2,
      Units.inchesToMeters(255)
    );
    public static final Translation2d NEAR_RIGHT_CORNER = Hub.NEAR_LEFT_CORNER;
    public static final Translation2d FAR_LEFT_CORNER = new Translation2d(
      LinesVertical.HUB_CENTER_METERS - WIDTH_METERS / 2,
      Units.inchesToMeters(255)
    );
    public static final Translation2d FAR_RIGHT_CORNER = Hub.FAR_LEFT_CORNER;

    // Relevant reference points on opposing side
    public static final Translation2d OPP_NEAR_LEFT_CORNER = new Translation2d(
      LinesVertical.HUB_CENTER_METERS + WIDTH_METERS / 2,
      Units.inchesToMeters(255)
    );
    public static final Translation2d OPP_NEAR_RIGHT_CORNER =
      Hub.OPP_NEAR_LEFT_CORNER;
    public static final Translation2d OPP_FAR_LEFT_CORNER = new Translation2d(
      LinesVertical.HUB_CENTER_METERS - WIDTH_METERS / 2,
      Units.inchesToMeters(255)
    );
    public static final Translation2d OPP_FAR_RIGHT_CORNER =
      Hub.OPP_FAR_LEFT_CORNER;
  }

  public static class LinesVertical {

    public static final double CENTER_METERS = FIELD_LENGTH_METERS / 2.0;
    public static final double STARTING_METERS = FIELD_LAYOUT.getTagPose(26)
      .get()
      .getX();

    public static final double BACK_HUB_METERS = FIELD_LAYOUT.getTagPose(20)
      .get()
      .getX();

    public static final double ALLIANCE_ZONE_METERS = STARTING_METERS;
    public static final double SCORE_ZONE_METERS = BACK_HUB_METERS;
    public static final double HUB_CENTER_METERS =
      FIELD_LAYOUT.getTagPose(26).get().getX() + Hub.WIDTH_METERS / 2.0;
    public static final double NEUTRAL_ZONE_NEAR_METERS =
      CENTER_METERS - Units.inchesToMeters(120);
    public static final double NEUTRAL_ZONE_FAR_METERS =
      CENTER_METERS + Units.inchesToMeters(120);
    public static final double OPP_HUB_CENTER_METERS =
      FIELD_LAYOUT.getTagPose(4).get().getX() + Hub.WIDTH_METERS / 2.0;
    public static final double OPP_ALLIANCE_ZONE_METERS = FIELD_LAYOUT.getTagPose(10)
      .get()
      .getX();
  }
}
