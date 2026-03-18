// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Add your docs here. */
public class Gyro extends SubsystemBase{

    private GyroIO gyroIO;

    private final GyroIOInputsAutoLogged gyroIOInputs = new GyroIOInputsAutoLogged();

    public Gyro(GyroIO gyroIO) {
        this.gyroIO = gyroIO;
    }

    /**
    * returns the gyroio
    */
    public GyroIO returnGyroIO() {
        return gyroIO;
    }

    @Override
    public void periodic() {
        gyroIO.updateInputs(gyroIOInputs);
        Logger.processInputs("gyro", gyroIOInputs);
    }



}
