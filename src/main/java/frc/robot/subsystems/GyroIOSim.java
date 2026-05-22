package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import org.ironmaple.simulation.drivesims.GyroSimulation;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import frc.robot.Constants;

public class GyroIOSim implements GyroIO {

    private GyroSimulation gyroSimulation;

    public GyroIOSim(GyroSimulation gyroSimulation2) {
        gyroSimulation = gyroSimulation2;
    }

    /**
    * updates the inputs
    */
    public void updateInputs(GyroIOInputs inputs) {
        inputs.gyroAngle = gyroSimulation.getGyroReading().getMeasure();
    }
    
    public Angle getGyroDirection() {
        if (gyroSimulation.getGyroReading().getMeasure() == null) return Angle.ofBaseUnits(0, Degrees);
        return gyroSimulation.getGyroReading().getMeasure();
    }

    public Rotation2d getRotation2d() {
        return gyroSimulation.getGyroReading();
    }

}