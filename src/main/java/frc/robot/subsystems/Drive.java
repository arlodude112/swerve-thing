// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import java.lang.reflect.Array;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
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

  private Translation2d frPosition = new Translation2d(11.375, -11.375);
  private Translation2d flPosition = new Translation2d(11.375, 11.375);
  private Translation2d brPosition = new Translation2d(-11.375, -11.375);
  private Translation2d blPosition = new Translation2d(-11.375, 11.375);

  private SwerveDriveKinematics swerveDriveKinematics = new SwerveDriveKinematics(flPosition, frPosition, blPosition, brPosition);

  private Gyro gyro;

  private SwerveDrivePoseEstimator poseEstimator;


  public Drive(
    DriveModuleIO FLdriveIO, DriveModuleIO FRdriveIO, 
    DriveModuleIO BLdriveIO, DriveModuleIO BRdriveIO, Gyro gyro) {

    FLdriveModule = new DriveModule(FLdriveIO, FLinputs);
    FRdriveModule = new DriveModule(FRdriveIO, FRinputs);
    BLdriveModule = new DriveModule(BLdriveIO, BLinputs);
    BRdriveModule = new DriveModule(BRdriveIO, BRinputs);

    this.FLdriveIO = FLdriveIO;
    this.FRdriveIO = FRdriveIO;
    this.BLdriveIO = BLdriveIO;
    this.BRdriveIO = BRdriveIO;

    this.gyro = gyro;
  }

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
    ChassisSpeeds frChassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(chassisSpeeds, new Rotation2d(gyro.returnGyroIO().getGyroDirection()));
    SwerveModuleState[] swerveModuleStates = swerveDriveKinematics.toSwerveModuleStates(frChassisSpeeds);

    swerveModuleStates[0].optimize(new Rotation2d(FLinputs.turnAbsolutePosition));
    swerveModuleStates[1].optimize(new Rotation2d(FRinputs.turnAbsolutePosition));
    swerveModuleStates[2].optimize(new Rotation2d(BLinputs.turnAbsolutePosition));
    swerveModuleStates[3].optimize(new Rotation2d(BRinputs.turnAbsolutePosition));

    FLdriveModule.setTurnPosition(swerveModuleStates[0].angle.getMeasure());
    FLdriveModule.setDriveVelocity(MetersPerSecond.of(swerveModuleStates[0].speedMetersPerSecond));
    FRdriveModule.setTurnPosition(swerveModuleStates[1].angle.getMeasure());
    FRdriveModule.setDriveVelocity(MetersPerSecond.of(swerveModuleStates[1].speedMetersPerSecond));
    BLdriveModule.setTurnPosition(swerveModuleStates[2].angle.getMeasure());
    BLdriveModule.setDriveVelocity(MetersPerSecond.of(swerveModuleStates[2].speedMetersPerSecond));
    BRdriveModule.setTurnPosition(swerveModuleStates[3].angle.getMeasure());
    BRdriveModule.setDriveVelocity(MetersPerSecond.of(swerveModuleStates[3].speedMetersPerSecond));

    Logger.recordOutput("SwerveModuleStates", swerveModuleStates);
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

      SwerveModuleState[] actualStates = new SwerveModuleState[4];
      LinearVelocity flMetersPerSecond = MetersPerSecond.of(((FLinputs.driveVelocity.in(RotationsPerSecond) * (0.102 * Math.PI)) / (6.12)));
      actualStates[0] = new SwerveModuleState(flMetersPerSecond, new Rotation2d(FLinputs.turnAbsolutePosition));
      LinearVelocity frMetersPerSecond = MetersPerSecond.of(((FRinputs.driveVelocity.in(RotationsPerSecond) * (0.102 * Math.PI)) / (6.12)));
      actualStates[1] = new SwerveModuleState(frMetersPerSecond, new Rotation2d(FRinputs.turnAbsolutePosition));
      LinearVelocity blMetersPerSecond = MetersPerSecond.of(((BLinputs.driveVelocity.in(RotationsPerSecond) * (0.102 * Math.PI)) / (6.12)));
      actualStates[2] = new SwerveModuleState(blMetersPerSecond, new Rotation2d(BLinputs.turnAbsolutePosition));
      LinearVelocity brMetersPerSecond = MetersPerSecond.of(((BRinputs.driveVelocity.in(RotationsPerSecond) * (0.102 * Math.PI)) / (6.12)));
      actualStates[3] = new SwerveModuleState(brMetersPerSecond, new Rotation2d(BRinputs.turnAbsolutePosition));

      Logger.recordOutput("ActualModuleStates", actualStates);
  }
}
