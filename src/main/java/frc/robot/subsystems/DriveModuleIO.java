// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.junction.AutoLog;

/** Add your docs here. */
public interface DriveModuleIO {

    @AutoLog
    public static class DriveIOInputs {

        // drive inputs
        public Angle drivePosition = Degrees.of(0.0);
        public AngularVelocity driveVelocity = DegreesPerSecond.of(0.0);
        public Voltage driveAppliedVolts = Volts.of(0.0);
        public Current driveCurrentAmps = Amps.of(0.0);

        // turn inputs
        public Angle turnAbsolutePosition = Degrees.of(0.0);
        public Angle turnPosition = Degrees.of(0.0);
        public AngularVelocity turnVelocityRadPerSec = DegreesPerSecond.of(0.0);
        public Voltage turnAppliedVolts = Volts.of(0.0);
        public Current turnCurrentAmps = Amps.of(0.0);

    }


    /**
    * updates the inputs
    */
    public default void updateInputs(DriveIOInputs inputs) {}

    /**
    * sets the velocity of the drive motor
    */
    public default void setDriveVelocity(LinearVelocity velocity) {}

    /**
    * sets the drive motors position
    */
    public default void setDrivePosition(Angle position) {}

    /**
    * returns the velocity of the drive motor
    */
    public default AngularVelocity getDriveVelocity() {
        return DegreesPerSecond.of(0.0);
    }

    /**
    * returns the position of the drive motor
    */
    public default Angle getDrivePosition() {
        return Degrees.of(0.0);
    }

    /**
    * returns the applied volts of the drive motor
    */
    public default Voltage getDriveVoltage() {
        return Volts.of(0.0);
    }

    /**
    * sets the velocity of the turn motor
    */
    public default void setTurnVelocity(AngularVelocity velocity) {}

    /**
    * sets the turn motors position
    */
    public default void setTurnPosition(Angle position) {}

    /**
    * returns the velocity of the turn motor
    */
    public default AngularVelocity getTurnVelocity() {
        return DegreesPerSecond.of(0.0);
    }

    /**
    * returns the position of the turn motor
    */
    public default Angle getTurnPosition() {
        return Degrees.of(0.0);
    }

    /**
    * returns the absolute position of the turn motor
    */
    public default Angle getTurnAbsolutePosition() {
        return Degrees.of(0.0);
    }

    /**
    * returns the applied volts of the turn motor
    */
    public default Voltage getTurnVoltage() {
        return Volts.of(0.0);
    }
}