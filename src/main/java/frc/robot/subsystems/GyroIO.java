// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecond;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.LinearVelocity;

/** Add your docs here. */
public interface GyroIO {

    @AutoLog
    public static class GyroIOInputs {
        Angle gyroAngle = Degrees.of(0.0);
       
    }

    /**
    * updates the inputs
    */
    public default void updateInputs(GyroIOInputs inputs) {}
    
    public default Angle getGyroDirection() {
        return Degrees.of(0.0);
    }

    public default Rotation2d getRotation2d() {
        return new Rotation2d();
    }

}
