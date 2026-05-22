// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.commands.SwerveCommand;
import frc.robot.subsystems.Drive;
import frc.robot.subsystems.Gyro;
import frc.robot.subsystems.GyroIO;
import frc.robot.subsystems.GyroIOPidgeon;
import frc.robot.subsystems.GyroIOSim;
import frc.robot.subsystems.DriveModule;
import frc.robot.subsystems.DriveModuleIO;
import frc.robot.subsystems.DriveModuleIOSim;
import frc.robot.subsystems.DriveModuleIOTalonFX;
import frc.robot.subsystems.driveConstants.BLDriveModuleConstants;
import frc.robot.subsystems.driveConstants.BRDriveModuleConstants;
import frc.robot.subsystems.driveConstants.DriveModuleConstants;
import frc.robot.subsystems.driveConstants.FLDriveModuleConstants;
import frc.robot.subsystems.driveConstants.FRDriveModuleConstants;

import static edu.wpi.first.units.Units.Inches;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final DriveModuleIO FLDriveIO;
  private final DriveModuleIO FRDriveIO;
  private final DriveModuleIO BLDriveIO;
  private final DriveModuleIO BRDriveIO;

  private final GyroIO GyroIO;

  private final Drive drive;

  private final Gyro Gyro;

  private final SwerveCommand swerveCommand;

  private final Joystick leftJoystick;
  private final Joystick rightJoystick;

  // SIM
  private SwerveDriveSimulation simulation = null;
  private static DriveTrainSimulationConfig driveTrainSimulationConfig;

  // Replace with CommandPS4Controller or CommandJoystick if needed
  // private final CommandXboxController m_driverController =
  //     new CommandXboxController(OperatorConstants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    if (RobotBase.isSimulation()) {

      driveTrainSimulationConfig = DriveTrainSimulationConfig.Default()
        .withGyro(COTS.ofPigeon2())
        .withSwerveModule(COTS.ofMark4(
          DCMotor.getKrakenX60(1),
          DCMotor.getFalcon500(1),
          COTS.WHEELS.COLSONS.cof,
          3))
        .withTrackLengthTrackWidth(Inches.of(24), Inches.of(24))
        .withBumperSize(Inches.of(30), Inches.of(30));

      
      simulation = new SwerveDriveSimulation(driveTrainSimulationConfig, new Pose2d(6, 6, new Rotation2d()));
      SimulatedArena.getInstance().addDriveTrainSimulation(simulation);

      FRDriveIO = new DriveModuleIOSim(simulation.getModules()[0]);
      FLDriveIO = new DriveModuleIOSim(simulation.getModules()[1]);
      BRDriveIO = new DriveModuleIOSim(simulation.getModules()[2]);
      BLDriveIO = new DriveModuleIOSim(simulation.getModules()[3]);
      GyroIO = new GyroIOSim(simulation.getGyroSimulation());

    } else {
      FLDriveIO = new DriveModuleIOTalonFX(new FLDriveModuleConstants()) {};
      FRDriveIO = new DriveModuleIOTalonFX(new FRDriveModuleConstants()) {};
      BLDriveIO = new DriveModuleIOTalonFX(new BLDriveModuleConstants()) {};
      BRDriveIO = new DriveModuleIOTalonFX(new BRDriveModuleConstants()) {};

      GyroIO = new GyroIOPidgeon() {};
    }

    Gyro = new Gyro(GyroIO);

    drive = new Drive(FLDriveIO, FRDriveIO, BLDriveIO, BRDriveIO, Gyro);

    leftJoystick = new Joystick(Constants.JoystickConstants.leftJoystickID);
    rightJoystick = new Joystick(Constants.JoystickConstants.rightJoystickID);

    swerveCommand = new SwerveCommand(drive, leftJoystick, rightJoystick);

    // Configure the trigger bindings
    configureBindings();

    drive.setDefaultCommand(swerveCommand);
  }

  public void updateSimulation() {

    SimulatedArena.getInstance().simulationPeriodic();
    Logger.recordOutput("FieldSimulation/RobotPosition", simulation.getSimulatedDriveTrainPose());

  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`

    // Schedule `exampleMethodCommand` when the Xbox controller's B button is pressed,
    // cancelling on release.
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  // public Command getAutonomousCommand() {
  //   // An example command will be run in autonomous
  //   return;
  // }
}
