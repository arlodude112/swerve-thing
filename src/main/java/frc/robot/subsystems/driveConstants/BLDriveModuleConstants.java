package frc.robot.subsystems.driveConstants;

public class BLDriveModuleConstants extends DriveModuleConstants {
    
    public BLDriveModuleConstants() {
        turnMotorID = 16;
        turnKp = 100;
        turnKd = 0;
        turnKi = 0;

        driveMotorID = 17;
        driveKp = 0.1;
        driveKd = 0;
        driveKi = 0;
        driveGearRatio = 6.12;

        canCoderID = 18;
        canCoderAbsoluteSensorDiscontinuityPoint = 0.5;
        canCoderMagnetOffset = 0.035889;
    }

}
