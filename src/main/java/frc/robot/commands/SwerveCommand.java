// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;
import frc.robot.subsystems.Drive;
import frc.robot.subsystems.DriveModule;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class SwerveCommand extends Command {

  private Drive drive;

  private Joystick joystickL;
  private Joystick joystickR;

  private DriveModule FLModule;
  private DriveModule FRModule;
  private DriveModule BLModule;
  private DriveModule BRModule;

  /** Creates a new Commanand */
  public SwerveCommand(Drive drive, Joystick joystickL, Joystick joystickR) {
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(drive);
    this.drive = drive;

    this.joystickL = joystickL;
    this.joystickR = joystickR;

    FLModule = drive.getFLDriveModule();
    FRModule = drive.getFRDriveModule();
    BLModule = drive.getBLDriveModule();
    BRModule = drive.getBRDriveModule();
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    // FLModule.setTurnPosition(Angle.ofBaseUnits(0, Degrees));
    // FRModule.setTurnPosition(Angle.ofBaseUnits(0, Degrees));
    // BLModule.setTurnPosition(Angle.ofBaseUnits(0, Degrees));
    // BRModule.setTurnPosition(Angle.ofBaseUnits(0, Degrees));
  }

  private Angle joystickLDirection;

  private LinearVelocity joystickLLinearVelocityX;
  private LinearVelocity joystickLLinearVelocityY;
  private AngularVelocity joystickRAngularVelocity;


  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    joystickLLinearVelocityX = MetersPerSecond.of(joystickL.getY() * 2);
    joystickLLinearVelocityY = MetersPerSecond.of(joystickL.getX() * 2);
    joystickRAngularVelocity = RotationsPerSecond.of(joystickR.getX() * 0.1);

    // FLModule.setTurnPosition(joystickLDirection);
    // FRModule.setTurnPosition(joystickLDirection);
    // BLModule.setTurnPosition(joystickLDirection);
    // BRModule.setTurnPosition(joystickLDirection);

    // FLModule.setDriveVelocity(joystickRAngularVelocity);
    // FRModule.setDriveVelocity(joystickRAngularVelocity);
    // BLModule.setDriveVelocity(joystickRAngularVelocity);
    // BRModule.setDriveVelocity(joystickRAngularVelocity);

    drive.doSwerveOrSomething(joystickLLinearVelocityX, joystickLLinearVelocityY, joystickRAngularVelocity);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
