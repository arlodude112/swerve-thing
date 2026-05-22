package frc.robot.subsystems.driveConstants;

public class FLDriveModuleConstants extends DriveModuleConstants {
    
    public FLDriveModuleConstants() {
        turnMotorID = 19;
        turnKp = 100;
        turnKd = 0;
        turnKi = 0;

        driveMotorID = 20;
        driveKp = 0.4;
        driveKd = 0;
        driveKi = 0;
        driveGearRatio = 6.12;
        driveDiameter = 0.102;

        canCoderID = 21;
        canCoderAbsoluteSensorDiscontinuityPoint = 0.5;
        canCoderMagnetOffset = -0.363770;
    }

}
