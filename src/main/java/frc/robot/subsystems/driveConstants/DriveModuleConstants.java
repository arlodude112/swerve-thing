package frc.robot.subsystems.driveConstants;

public class DriveModuleConstants {

    public int turnMotorID;
    public double turnKp;
    public double turnKd;
    public double turnKi;

    public int driveMotorID;
    public double driveKp;
    public double driveKd;
    public double driveKi;
    public double driveGearRatio;
    public double driveDiameter;

    public int canCoderID;
    public double canCoderAbsoluteSensorDiscontinuityPoint;
    public double canCoderMagnetOffset;

    public DriveModuleConstants() {

        turnMotorID = 0;
        turnKp = 0;
        turnKd = 0;
        turnKi = 0;

        driveMotorID = 0;
        driveKp = 0;
        driveKd = 0;
        driveKi = 0;
        driveGearRatio = 0;
        driveDiameter = 0;

        canCoderID = 0;
        canCoderAbsoluteSensorDiscontinuityPoint = 0;
        canCoderMagnetOffset = 0;

    }
}
