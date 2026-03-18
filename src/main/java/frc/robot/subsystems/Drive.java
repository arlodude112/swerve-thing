// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.lang.reflect.Array;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Add your docs here. */
public class Drive extends SubsystemBase {

  private DriveModule FLdriveModule;
  private DriveModule FRdriveModule;
  private DriveModule BLdriveModule;
  private DriveModule BRdriveModule;

  private DriveModuleIO FLdriveIO;
  private DriveModuleIO FRdriveIO;
  private DriveModuleIO BLdriveIO;
  private DriveModuleIO BRdriveIO;

  private final DriveIOInputsAutoLogged FLinputs = new DriveIOInputsAutoLogged();
  private final DriveIOInputsAutoLogged FRinputs = new DriveIOInputsAutoLogged();
  private final DriveIOInputsAutoLogged BLinputs = new DriveIOInputsAutoLogged();
  private final DriveIOInputsAutoLogged BRinputs = new DriveIOInputsAutoLogged();

  private Translation2d frPosition = new Translation2d(11.375, 11.375);
  private Translation2d flPosition = new Translation2d(11.375, -11.375);
  private Translation2d brPosition = new Translation2d(-11.375, 11.375);
  private Translation2d blPosition = new Translation2d(-11.375, -11.375);

  private SwerveDriveKinematics swerveDriveKinematics = new SwerveDriveKinematics(flPosition, frPosition, blPosition, brPosition);

  public Drive(
    DriveModuleIO FLdriveIO, DriveModuleIO FRdriveIO, 
    DriveModuleIO BLdriveIO, DriveModuleIO BRdriveIO) {

    FLdriveModule = new DriveModule(FLdriveIO, FLinputs);
    FRdriveModule = new DriveModule(FRdriveIO, FRinputs);
    BLdriveModule = new DriveModule(BLdriveIO, BLinputs);
    BRdriveModule = new DriveModule(BRdriveIO, BRinputs);

    this.FLdriveIO = FLdriveIO;
    this.FRdriveIO = FRdriveIO;
    this.BLdriveIO = BLdriveIO;
    this.BRdriveIO = BRdriveIO;

    
  }

  /**
   * docs
   */
  public void exampleMethod() {}

  /**
   * returns the FL driveModule
   */
  public DriveModule getFLDriveModule() {
    return FLdriveModule;
  }

  /**
   * returns the FR driveModule
   */
  public DriveModule getFRDriveModule() {
    return FRdriveModule;
  }

  /**
   * returns the BL driveModule
   */
  public DriveModule getBLDriveModule() {
    return BLdriveModule;
  }

  /**
   * returns the BR driveModule
   */
  public DriveModule getBRDriveModule() {
    return BRdriveModule;
  }

  public void doSwerveOrSomething(LinearVelocity x, LinearVelocity y, AngularVelocity omega) {
    ChassisSpeeds chassisSpeeds = new ChassisSpeeds(x, y, omega);
    SwerveModuleState[] swerveModuleStates = swerveDriveKinematics.toSwerveModuleStates(chassisSpeeds);

    FLdriveModule.setTurnPosition(swerveModuleStates[0].angle.getMeasure());
    FLdriveModule.setDriveVelocity(RotationsPerSecond.of(swerveModuleStates[0].speedMetersPerSecond));
    FRdriveModule.setTurnPosition(swerveModuleStates[1].angle.getMeasure());
    FRdriveModule.setDriveVelocity(RotationsPerSecond.of(swerveModuleStates[1].speedMetersPerSecond));
    BLdriveModule.setTurnPosition(swerveModuleStates[2].angle.getMeasure());
    BLdriveModule.setDriveVelocity(RotationsPerSecond.of(swerveModuleStates[2].speedMetersPerSecond));
    BRdriveModule.setTurnPosition(swerveModuleStates[3].angle.getMeasure());
    BRdriveModule.setDriveVelocity(RotationsPerSecond.of(swerveModuleStates[3].speedMetersPerSecond));
  }
  
  @Override
  public void periodic() {
      FLdriveIO.updateInputs(FLinputs);
      Logger.processInputs("drive/flModule", FLinputs);
      FRdriveIO.updateInputs(FRinputs);
      Logger.processInputs("drive/frModule", FRinputs);
      BLdriveIO.updateInputs(BLinputs);
      Logger.processInputs("drive/blModule", BLinputs);
      BRdriveIO.updateInputs(BRinputs);
      Logger.processInputs("drive/brModule", BRinputs);
  }
}
