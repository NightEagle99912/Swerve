package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Robot;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;

public class Swerve extends SubsystemBase {
  private final SwerveModule frontLeft = new SwerveModule(
      24, 22, 9,
      false, true,
      -0.16552734375);
  private final SwerveModule frontRight = new SwerveModule(
      28, 3, 10,
      true, true,
      -0.363525390625);
  private final SwerveModule backLeft = new SwerveModule(
      6, 23, 11,
      false, true,
      0.252197265625);
  private final SwerveModule backRight = new SwerveModule(
      8, 7, 12,
      true, true,
      0.33056640625);
  private final Pigeon2 gyro = new Pigeon2(Constants.Swerve.PIGEON_ID);
  public final SwerveDrivePoseEstimator poseEstimator = new SwerveDrivePoseEstimator(
        Constants.Swerve.KINEMATICS,
        new Rotation2d(this.getGyroAngle()),
        this.getModulePositions(),
        new Pose2d(0.0, 0.0, new Rotation2d(this.getGyroAngle())),
        VecBuilder.fill(0.1, 0.1, 0.1), // Odometry
        VecBuilder.fill(0.9, 0.9, 2.0)); // Vision
  public Pose2d getPose() {
    return this.poseEstimator.getEstimatedPosition();
  }
  public SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[]{
        this.frontLeft.getPosition(),
        this.frontRight.getPosition(),
        this.backLeft.getPosition(),
        this.backRight.getPosition()
    };
  }
  public void driveRobotRelative(ChassisSpeeds speeds, boolean robotOriented) {
        ChassisSpeeds relativeSpeeds;
        if (robotOriented) relativeSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(speeds, this.getPose().getRotation());
        else relativeSpeeds = speeds;
        ChassisSpeeds discretizeSpeeds = ChassisSpeeds.discretize(relativeSpeeds, Robot.kDefaultPeriod);
        SwerveModuleState[] states = Constants.Swerve.KINEMATICS.toSwerveModuleStates(discretizeSpeeds);
        // 有輪子超過最大速度時，四輪等比例縮小，保持行進方向不變
        SwerveDriveKinematics.desaturateWheelSpeeds(states, Constants.Swerve.MAX_VELOCITY);
        this.setDesiredState(states);
  }
  public void setDesiredState(SwerveModuleState[] states) {
        this.frontLeft.setDesiredState(states[0]);
        this.frontRight.setDesiredState(states[1]);
        this.backLeft.setDesiredState(states[2]);
        this.backRight.setDesiredState(states[3]);
  }
  public double getGyroAngle() {
        // getRotation2d() 已經是逆時針為正，和 WPILib 同方向，不用再加負號
        return MathUtil.angleModulus(this.gyro.getRotation2d().getRadians());
  }
  private final StructPublisher<Pose2d> pose = NetworkTableInstance.getDefault()
        .getStructTopic("Component/SwervePose", Pose2d.struct).publish();
  @Override
  public void periodic() {
      // Add vision measurement...
      this.poseEstimator.update(new Rotation2d(this.getGyroAngle()), this.getModulePositions());
      this.pose.accept(this.getPose());
  }
  public void stopModules() {
    this.driveRobotRelative(new ChassisSpeeds(), true);
  }
} 

