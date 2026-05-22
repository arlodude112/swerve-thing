// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.DifferentialSensorsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.DifferentialSensorSourceValue;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.subsystems.driveConstants.DriveModuleConstants;

/** Add your docs here. */
public class DriveModuleIOTalonFX implements DriveModuleIO {

    TalonFX driveMotor;
    TalonFX turnMotor;
    CANcoder cancoder;

    DriveModuleConstants constants;

    public DriveModuleIOTalonFX (DriveModuleConstants constants) {

        this.constants = constants;

        driveMotor = new TalonFX(constants.driveMotorID, "Drivebase 2025");
        turnMotor = new TalonFX(constants.turnMotorID, "Drivebase 2025");
        cancoder = new CANcoder(constants.canCoderID, "Drivebase 2025");

        // Create drive status signals
        drivePosition = driveMotor.getPosition();
        driveVelocity = driveMotor.getVelocity();
        driveAppliedVolts = driveMotor.getMotorVoltage();
        driveCurrent = driveMotor.getStatorCurrent();

        // Create turn status signals
        turnAbsolutePosition = cancoder.getAbsolutePosition();
        turnPosition = turnMotor.getPosition();
        turnVelocity = turnMotor.getVelocity();
        turnAppliedVolts = turnMotor.getMotorVoltage();
        turnCurrent = turnMotor.getStatorCurrent();

        TalonFXConfiguration driveMotorConfig = new TalonFXConfiguration();
        TalonFXConfiguration turnMotorConfig = new TalonFXConfiguration();
        CANcoderConfiguration canCoderConfiguration = new CANcoderConfiguration();
        DifferentialSensorsConfigs differentialSensorsConfigs = new DifferentialSensorsConfigs();

        driveMotorConfig.Slot0.kP = constants.driveKp;
        driveMotorConfig.Slot0.kD = constants.driveKd;
        driveMotorConfig.Slot0.kI = constants.driveKi;

        turnMotorConfig.Slot0.kP = constants.turnKp;
        turnMotorConfig.Slot0.kD = constants.turnKd;
        turnMotorConfig.Slot0.kI = constants.turnKi;
        turnMotorConfig.ClosedLoopGeneral.ContinuousWrap = true;
        turnMotorConfig.Feedback.FeedbackRemoteSensorID = constants.canCoderID;
        turnMotorConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
        turnMotorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        turnMotorConfig.Feedback.RotorToSensorRatio = 21.4286;

        canCoderConfiguration.MagnetSensor.AbsoluteSensorDiscontinuityPoint = constants.canCoderAbsoluteSensorDiscontinuityPoint;
        canCoderConfiguration.MagnetSensor.MagnetOffset = constants.canCoderMagnetOffset;
        canCoderConfiguration.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
        
        driveMotor.getConfigurator().apply(driveMotorConfig);
        turnMotor.getConfigurator().apply(turnMotorConfig);
        cancoder.getConfigurator().apply(canCoderConfiguration);
    }

    // status signals for drive motor
    private final StatusSignal<Angle> drivePosition;
    private final StatusSignal<AngularVelocity> driveVelocity;
    private final StatusSignal<Voltage> driveAppliedVolts;
    private final StatusSignal<Current> driveCurrent;

    // status signals for turn motor
    private final StatusSignal<Angle> turnAbsolutePosition;
    private final StatusSignal<Angle> turnPosition;
    private final StatusSignal<AngularVelocity> turnVelocity;
    private final StatusSignal<Voltage> turnAppliedVolts;
    private final StatusSignal<Current> turnCurrent;

    /**
    * updates the inputs
    */
    @Override
    public void updateInputs(DriveIOInputs inputs) {

        // update status signals
        BaseStatusSignal.refreshAll(drivePosition, driveVelocity, driveAppliedVolts, driveCurrent);
        BaseStatusSignal.refreshAll(turnPosition, turnVelocity, turnAppliedVolts, turnCurrent);
        BaseStatusSignal.refreshAll(turnAbsolutePosition);

        // drive inputs
        inputs.drivePosition = drivePosition.getValue();
        inputs.driveVelocity = driveVelocity.getValue();
        inputs.driveAppliedVolts = driveAppliedVolts.getValue();
        inputs.driveCurrentAmps = driveCurrent.getValue();

        // turn inputs
        inputs.turnAbsolutePosition = turnAbsolutePosition.getValue();
        inputs.turnPosition = turnPosition.getValue();
        inputs.turnVelocityRadPerSec = turnVelocity.getValue();
        inputs.turnAppliedVolts = turnAppliedVolts.getValue();
        inputs.turnCurrentAmps = turnCurrent.getValue();

       

    }

    private double driveCircumference;

    /**
    * sets the velocity of the drive motor
    */
    @Override
    public void setDriveVelocity(LinearVelocity velocity) {
        driveCircumference = constants.driveDiameter * Math.PI;
        AngularVelocity rotationsPerSecond = RotationsPerSecond.of(((velocity.in(MetersPerSecond) / (driveCircumference)) * (constants.driveGearRatio)));
        VelocityVoltage velocityVoltage = new VelocityVoltage(rotationsPerSecond);
        driveMotor.setControl(velocityVoltage);
    }

    /**
    * sets the drive motors position
    */
    @Override
    public void setDrivePosition(Angle position) {}

    /**
    * returns the velocity of the drive motor
    */
    @Override
    public AngularVelocity getDriveVelocity() {
        return driveVelocity.getValue();
    }

    /**
    * returns the position of the drive motor
    */
    @Override
    public Angle getDrivePosition() {
        return drivePosition.getValue();
    }

    /**
    * returns the applied volts of the drive motor
    */
    @Override
    public Voltage getDriveVoltage() {
        return driveAppliedVolts.getValue();
    }

    /**
    * sets the velocity of the turn motor
    */
    @Override
    public void setTurnVelocity(AngularVelocity velocity) {}

    /**
    * sets the turn motors position
    */
    @Override
    public void setTurnPosition(Angle position) {
        PositionVoltage positionVoltage = new PositionVoltage(position);
        turnMotor.setControl(positionVoltage);
    }

    /**
    * returns the velocity of the turn motor
    */
    @Override
    public AngularVelocity getTurnVelocity() {
        return turnVelocity.getValue();
    }

    /**
    * returns the position of the turn motor
    */
    @Override
    public Angle getTurnPosition() {
        return turnPosition.getValue();
    }

    /**
    * returns the absolute position of the turn motor
    */
    @Override
    public Angle getTurnAbsolutePosition() {
        return turnAbsolutePosition.getValue();
    }

    /**
    * returns the applied volts of the turn motor
    */
    @Override
    public Voltage getTurnVoltage() {
        return turnAppliedVolts.getValue();
    }

}