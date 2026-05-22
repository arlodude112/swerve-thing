package frc.robot.subsystems.driveConstants;

public class BRDriveModuleConstants extends DriveModuleConstants {
    
    public BRDriveModuleConstants() {
        turnMotorID = 10;
        turnKp = 100;
        turnKd = 0;
        turnKi = 0;

        driveMotorID = 11;
        driveKp = 0.4;
        driveKd = 0;
        driveKi = 0;
        driveGearRatio = 6.12;
        driveDiameter = 0.102;

        canCoderID = 12;  
        canCoderAbsoluteSensorDiscontinuityPoint = 0.5;
        canCoderMagnetOffset = -0.192871 + 0.5;
    }

}
