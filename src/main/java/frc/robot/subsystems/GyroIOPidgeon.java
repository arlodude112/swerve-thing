// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import frc.robot.Constants;

/** Add your docs here. */
public class GyroIOPidgeon implements GyroIO {

    private final Pigeon2 gyro;
    private final CANBus canivore = new CANBus("Drivebase 2025");

    // creates status signals
    private final StatusSignal<Angle> gyroAngle;

    public GyroIOPidgeon() {
        gyro = new Pigeon2(Constants.gyroDeviceID, canivore);
        gyro.reset();

        // Create gyro status signals
        gyroAngle = gyro.getYaw();
    }

    /**
    * updates the inputs
    */
    public void updateInputs(GyroIOInputs inputs) {
        BaseStatusSignal.refreshAll(gyroAngle);
        inputs.gyroAngle = gyroAngle.getValue();
    }
    
    public Angle getGyroDirection() {
        return gyroAngle.getValue();
    }

    public Rotation2d getRotation2d() {
        return Rotation2d.fromDegrees(gyroAngle.getValue().magnitude());
    }


}
