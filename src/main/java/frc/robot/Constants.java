// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }
  public static final class Swerve {
    // Module
    public static final double TRACK_WIDTH = Units.inchesToMeters(12.75);
    public static final double TRACK_LENGTH = Units.inchesToMeters(12.75);
    public static final double DRIVE_GEAR_RATIO = 57.0 / 7.0;
    public static final double TURN_GEAR_RATIO = 150.0 / 7.0;
    public static final double WHEEL_RADIUS = Units.inchesToMeters(3.935 / 2.0);
    public static final int PIGEON_ID = 13;

    // Phycical Limit
    public static final double MAX_MOTOR_RPM = 4675.0;
    public static final double MAX_VELOCITY = (MAX_MOTOR_RPM / 60.0) / DRIVE_GEAR_RATIO * 2.0 * WHEEL_RADIUS * Math.PI;
    // 角速度 = 線速度 / 輪子到車中心的距離 (旋轉半徑)
    public static final double MAX_ANGULAR_VELOCITY = MAX_VELOCITY / Math.hypot(TRACK_LENGTH / 2.0, TRACK_WIDTH / 2.0);

    public static final SwerveDriveKinematics KINEMATICS = new SwerveDriveKinematics(
        new Translation2d(TRACK_LENGTH / 2.0, TRACK_WIDTH / 2.0),
        new Translation2d(TRACK_LENGTH / 2.0, -TRACK_WIDTH / 2.0),
        new Translation2d(-TRACK_LENGTH / 2.0, TRACK_WIDTH / 2.0),
        new Translation2d(-TRACK_LENGTH / 2.0, -TRACK_WIDTH / 2.0));
  }
}
