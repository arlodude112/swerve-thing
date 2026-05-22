package frc.robot.subsystems.driveConstants;

public class FRDriveModuleConstants extends DriveModuleConstants {
    
    public FRDriveModuleConstants() {
        turnMotorID = 13;
        turnKp = 100;
        turnKd = 0;
        turnKi = 0;

        driveMotorID = 14;
        driveKp = 0.4;
        driveKd = 0;
        driveKi = 0;
        driveGearRatio = 6.12;
        driveDiameter = 0.102;

        canCoderID = 15;
        canCoderAbsoluteSensorDiscontinuityPoint = 0.5;
        canCoderMagnetOffset = 0.158203 - 0.5;
    }

}
