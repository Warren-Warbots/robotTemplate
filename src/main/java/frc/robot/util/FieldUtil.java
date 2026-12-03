package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

public class FieldUtil {

  public static Pose2d getExamplePose() {
    return FmsUtil.isRedAlliance() ? new Pose2d(7.0, 3.0, Rotation2d.kCCW_90deg)
        : new Pose2d(7, 0, Rotation2d.kCCW_90deg);
  }

  public static double angleBetweenRotation2ds(Rotation2d a, Rotation2d b) {
    double phi = Math.abs(a.getDegrees() - b.getDegrees()) % 360;
    return phi > 180 ? 360 - phi : phi;
  }

  public static Rotation2d getFieldRelativeAngleToPose(Pose2d current, Pose2d target) {
    return getFieldRelativeAngleToPose(current.getTranslation(), target.getTranslation());
  }

  public static Rotation2d getFieldRelativeAngleToPose(Pose2d current, Translation2d target) {
    return getFieldRelativeAngleToPose(current.getTranslation(), target);
  }

  public static Rotation2d getFieldRelativeAngleToPose(Translation2d current, Pose2d target) {
    return getFieldRelativeAngleToPose(current, target.getTranslation());
  }

  public static Rotation2d getFieldRelativeAngleToPose(Translation2d current, Translation2d target) {
    return Rotation2d.fromRadians(Math.atan2(target.getY() - current.getY(), target.getX() - current.getX()));
  }

  public static boolean onField(Pose2d robotPose2D) {
    return ((robotPose2D.getX() > -8.25)
        && (robotPose2D.getX() < 8.25)
        && (robotPose2D.getY() > -4.0)
        && (robotPose2D.getY() < 4.0));
  }

}