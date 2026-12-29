// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import java.util.function.Supplier;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants;
import frc.robot.Joysticks;
import frc.robot.Joysticks.AlignMode;
import frc.robot.subsystems.Swerve;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class DriveCmd extends Command {
  private final Swerve swerve;
	private final Supplier<Joysticks.DriveInputs> driveInputs;
	
	private final PIDController xPid = new PIDController(5.0, 0.0, 0.01);
	private final PIDController yPid = new PIDController(5.0, 0.0, 0.01);
	private final PIDController turnPid = new PIDController(6.0, 0.0, 0.04);

	private final SlewRateLimiter xLimiter = new SlewRateLimiter(4.5);
	private final SlewRateLimiter yLimiter = new SlewRateLimiter(4.5);
	private final SlewRateLimiter rLimiter = new SlewRateLimiter(4.5);

  private AlignMode lastAlignMode = AlignMode.None;

  public DriveCmd(Swerve swerve, Supplier<Joysticks.DriveInputs> driveInputs) {
    this.swerve = swerve;
		this.driveInputs = driveInputs;
		this.turnPid.enableContinuousInput(-Math.PI, Math.PI);
		this.addRequirements(this.swerve);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    // 平常場地導向；按住左肩鍵 (oriented) 時切成車體導向
    boolean fieldOriented = !this.driveInputs.get().oriented;
    this.swerve.driveRobotRelative(this.getSpeeds(), fieldOriented);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    this.swerve.stopModules();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
  public ChassisSpeeds getSpeeds() {
		double x = this.xLimiter.calculate(-this.driveInputs.get().leftY);
		double y = this.yLimiter.calculate(-this.driveInputs.get().leftX);
		double rot = this.rLimiter.calculate(-this.driveInputs.get().rightX);

		double theta = Math.atan2(y, x);
		double r = Math.hypot(x, y);
		
		r = this.deadZone(r, this.driveInputs.get().deadZone);
		rot = this.deadZone(rot, this.driveInputs.get().deadZone);

		r = r * r;
		rot = rot * rot * Math.signum(rot);

		double xSpeed = r * Math.cos(theta) * Constants.Swerve.MAX_VELOCITY;
		double ySpeed = r * Math.sin(theta) * Constants.Swerve.MAX_VELOCITY;
		double rSpeed = rot * Constants.Swerve.MAX_ANGULAR_VELOCITY;

		return new ChassisSpeeds(xSpeed * 0.5, ySpeed*0.5, rSpeed*0.5); 
	}
  
  public double deadZone(double input, double deadZone) {
		if (Math.abs(input) < deadZone) return 0.0;
		else if (input > 1.0) return 1.0;
		else if (input < -1.0) return -1.0;
		else return (input - deadZone) / (1.0 - deadZone);
	}
}
