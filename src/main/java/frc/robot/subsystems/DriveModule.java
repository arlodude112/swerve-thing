// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.subsystems.DriveModuleIO.DriveIOInputs;

/** Add your docs here. */
public class DriveModule {

    private final DriveModuleIO driveIO;
    private DriveIOInputsAutoLogged driveIOInputsAutoLogged;

    public DriveModule(DriveModuleIO driveIO, DriveIOInputsAutoLogged driveIOinputsAutoLogged) {
        this.driveIO = driveIO;
        this.driveIOInputsAutoLogged = driveIOinputsAutoLogged;
    }

    /**
    * sets the velocity of the drive motor
    */
    public void setDriveVelocity(LinearVelocity velocity) {
        driveIO.setDriveVelocity(velocity);
    }

    /**
    * sets the drive motors position
    */
    public void setDrivePosition(Angle position) {
        driveIO.setDrivePosition(position);
    }

    /**
    * returns the velocity of the drive motor
    */
    public AngularVelocity getDriveVelocity() {
        return driveIOInputsAutoLogged.driveVelocity;
    }

    /**
    * returns the position of the drive motor
    */
    public Angle getDrivePosition() {
        return driveIOInputsAutoLogged.drivePosition;
    }

    /**
    * returns the applied volts of the drive motor
    */
    public Voltage getDriveVoltage() {
        return driveIOInputsAutoLogged.driveAppliedVolts;
    }

    /**
    * sets the velocity of the turn motor
    */
    public void setTurnVelocity(AngularVelocity velocity) {
        driveIO.setTurnVelocity(velocity);
    }

    /**
    * sets the turn motors position
    */
    public void setTurnPosition(Angle position) {
        driveIO.setTurnPosition(position);
    }

    /**
    * returns the velocity of the turn motor
    */
    public AngularVelocity getTurnVelocity() {
        return driveIOInputsAutoLogged.turnVelocityRadPerSec;
    }

    /**
    * returns the position of the turn motor
    */
    public Angle getTurnPosition() {
        return driveIOInputsAutoLogged.turnPosition;
    }

    /**
    * returns the absolute position of the turn motor
    */
    public Angle getTurnAbsolutePosition() {
        return driveIOInputsAutoLogged.turnAbsolutePosition;
    }

    /**
    * returns the applied volts of the turn motor
    */
    public Voltage getTurnVoltage() {
        return driveIOInputsAutoLogged.turnAppliedVolts;
    }

}
