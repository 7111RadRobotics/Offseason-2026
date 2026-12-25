package team7111.robot.utils.gyro;

import java.util.function.Supplier;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.OnboardIMUSim;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.hardware.imu.OnboardIMU.MountOrientation;

public class SimSwerveGyro extends SimGyro {

    private SwerveModuleVelocity[] states;
    private Supplier<SwerveModuleVelocity[]> statesSupplier;
    private SwerveDriveKinematics kinematics;
    private OnboardIMU gyro = new OnboardIMU(MountOrientation.FLAT);
    private Rotation2d gyroRotation = Rotation2d.ZERO;

    private double updateRate = 0.02;
    private double invertValue = 1;

    public SimSwerveGyro(Supplier<SwerveModuleVelocity[]> states, SwerveDriveKinematics kinematics){
      
    }

    @Override
    public Rotation2d getYaw() {
        return gyroRotation;
    }

    @Override
    public void setYaw(Rotation2d rotation) {
        OnboardIMUSim.setYaw(rotation.getRadians());
    }

    @Override
    public void invertYaw(boolean isCCW) {
        invertValue = isCCW
            ? -1
            : 1;
    }

    @Override
    public void update(){
        states = statesSupplier.get();

        ChassisVelocities speeds = kinematics.toChassisVelocities(states);
        double degreeRate = UnitConversions.radiansToDegrees(speeds.omega *invertValue) * updateRate;
        double rotationDegrees = UnitConversions.radiansToDegrees(OnboardIMUSim.getYawTrim());

        rotationDegrees += degreeRate;
        if(rotationDegrees > 180){
            rotationDegrees = -180 + (rotationDegrees % 180);
        }else if(rotationDegrees < -180){
            rotationDegrees = 180 - (rotationDegrees % -180);
        }

        gyroRotation = Rotation2d.fromDegrees(rotationDegrees);
        OnboardIMUSim.setYaw(UnitConversions.degreesToRadians(rotationDegrees));
    }

}
