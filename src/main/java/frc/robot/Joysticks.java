package frc.robot;

import java.util.function.Supplier;

import edu.wpi.first.wpilibj.PS5Controller;
import edu.wpi.first.wpilibj.XboxController;

public class Joysticks {
    private final XboxController driver = new XboxController(0);
    private final PS5Controller controller = new PS5Controller(1);

    // ---------- Suppliers ---------- //
            
    public final Supplier<Boolean> wantResetArm = () -> this.driver.getRightBumperButton();
    public final Supplier<Boolean> wantOffsetArmPositive = () -> this.controller.getLeftX() > 0.9 && this.controller.getL3Button();
    public final Supplier<Boolean> wantOffsetArmNegative = () -> this.controller.getLeftX() < -0.9 && this.controller.getL3Button();

    public enum AlignMode {
        None,
        ReefAlign,   
        ThroughAlign,
        AlgaeAlign,
        BargeAlign
    }

    public static class DriveInputs {
        public double leftY;
        public double leftX;
        public double rightX;
        public double deadZone;
        public AlignMode alignMode;
        public boolean oriented;

        public boolean isNonZero() {
            return Math.abs(leftX) > deadZone ||
                Math.abs(leftY) > deadZone ||
                Math.abs(rightX) > deadZone;
        }

        public DriveInputs getRedFlipped() {
            DriveInputs flipped = new DriveInputs();
            flipped.leftX = this.leftX;
            flipped.leftY = this.leftY;
            flipped.rightX = this.rightX;
            flipped.deadZone = deadZone;
            flipped.alignMode = alignMode;
            flipped.oriented = oriented;
            return flipped;
        }
    }

    public DriveInputs getDriveInput() {
        DriveInputs input = new DriveInputs();
        input.leftX = -this.driver.getLeftX() * (Robot.isRedAlliance ? -1.0 : 1.0);
        input.leftY = -this.driver.getLeftY() * (Robot.isRedAlliance ? -1.0 : 1.0);
        input.rightX = -this.driver.getRightX();
        input.oriented = this.driver.getLeftBumperButton();
        input.deadZone = 0.05;
        
        
        return input;
    }
}
