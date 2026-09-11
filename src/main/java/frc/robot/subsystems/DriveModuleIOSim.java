// // Copyright (c) FIRST and other WPILib contributors.
// // Open Source Software; you can modify and/or share it under the terms of
// // the WPILib BSD license file in the root directory of this project.

// package frc.robot.subsystems;

// import static edu.wpi.first.units.Units.Inches;

// import org.ironmaple.simulation.SimulatedArena;
// import org.ironmaple.simulation.drivesims.COTS;
// import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
// import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
// import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
// import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
// import org.ironmaple.simulation.motorsims.SimulatedMotorController;

// import edu.wpi.first.math.geometry.Pose2d;
// import edu.wpi.first.math.geometry.Rotation2d;
// import edu.wpi.first.math.system.plant.DCMotor;

// /** Add your docs here. */
// public class DriveModuleIOSim {

//         private SwerveModuleSimulation moduleSimulation;

//         private SimulatedMotorController.GenericMotorController driveMotor;
//         private SimulatedMotorController.GenericMotorController turnMotor;

//         private SwerveModuleSimulationConfig moduleConfig;

//         public DriveModuleIOSim() {
//                 moduleConfig = new SwerveModuleSimulationConfig(DCMotor.getKrakenX44(1), 
//                         null, 
//                         6.12, 
//                         0, 
//                         null, 
//                         null, 
//                         null, 
//                         null, 
//                         0);
//                 moduleSimulation = new SwerveModuleSimulation(moduleConfig);

//                 driveMotor = moduleSimulation.useGenericMotorControllerForDrive().withCurrentLimit(null);
//                 turnMotor = moduleSimulation.useGenericControllerForSteer().withCurrentLimit(null);
//         }


// }

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.VoltsPerRadianPerSecond;

import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedMotorController;
import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.BaseStatusSignal;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;


public class DriveModuleIOSim implements DriveModuleIO {
  
  private final SwerveModuleSimulation moduleSimulation;
  private final SimulatedMotorController.GenericMotorController driveMotor;
  private final SimulatedMotorController.GenericMotorController turnMotor;
  private final PIDController driveController;
  private final PIDController turnController;

  private final double KV;
  private final double KS;
  private double driveAppliedVolts;
  private double driveFFVolts;
  private double turnAppliedVolts;

  public DriveModuleIOSim(SwerveModuleSimulation moduleSimulation) {
    this.moduleSimulation = moduleSimulation;
    this.driveMotor = moduleSimulation.useGenericMotorControllerForDrive();
    this.turnMotor = moduleSimulation.useGenericControllerForSteer();

    this.driveController = new PIDController(0.08498, 0, 0);
    this.turnController = new PIDController(100, 0, 0.5);

    turnController.enableContinuousInput(-Math.PI, Math.PI);

    KV = 12.0/1.9;
    KS = 0.001;
  }

  @Override
    public void updateInputs(DriveIOInputs inputs) {

      driveAppliedVolts = driveFFVolts + driveController.calculate(moduleSimulation.getDriveWheelFinalSpeed().in(RadiansPerSecond));
      turnAppliedVolts =  turnController.calculate(moduleSimulation.getSteerAbsoluteFacing().getRadians());

      driveMotor.requestVoltage(Volts.of(driveAppliedVolts));
      turnMotor.requestVoltage(Volts.of(turnAppliedVolts));

        // drive inputs
        inputs.drivePosition = moduleSimulation.getDriveWheelFinalPosition();
        inputs.driveVelocity = moduleSimulation.getDriveWheelFinalSpeed();
        inputs.driveAppliedVolts = moduleSimulation.getDriveMotorAppliedVoltage();
        inputs.driveCurrentAmps = moduleSimulation.getDriveMotorStatorCurrent();

        // turn inputs
        inputs.turnAbsolutePosition = moduleSimulation.getSteerAbsoluteAngle();
        inputs.turnPosition = moduleSimulation.getSteerAbsoluteAngle();
        inputs.turnVelocityRadPerSec = moduleSimulation.getSteerAbsoluteEncoderSpeed();
        inputs.turnAppliedVolts = moduleSimulation.getSteerMotorAppliedVoltage();
        inputs.turnCurrentAmps = moduleSimulation.getSteerMotorStatorCurrent();
    }

  @Override
  public void setDriveVelocity(LinearVelocity velocity) {
    driveFFVolts = KS * Math.signum(velocity.in(MetersPerSecond)) + KV * velocity.in(MetersPerSecond);
    driveController.setSetpoint(velocity.in(MetersPerSecond));
  }

  @Override
  public void setTurnPosition(Angle position) {
   turnController.setSetpoint(position.in(Radians));
  }
}