package team7111.robot.utils.gyro;

import com.studica.frc.Navx;

import static org.wpilib.units.Units.Degrees;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.util.UnitConversions;

public class NavXGyro implements GenericGyro{
    private Navx gyro;

    private Rotation3d gyroValues = new Rotation3d();
    private Rotation2d yawOffset = Rotation2d.ZERO;
    private Rotation2d pitchOffset = Rotation2d.ZERO;
    private Rotation2d rollOffset = Rotation2d.ZERO;

    private double yawInversion = 1;
    private double pitchInversion = 1;
    private double rollInversion = 1;

    private double permaOffset = 0;
    public NavXGyro(int id){
        gyro = new Navx(id);
    }

    public Rotation2d getYaw(){
        return gyroValues.toRotation2d();
    }

    public Rotation2d getPitch(){
        return Rotation2d.fromRadians(gyroValues.getY());
    }

    public Rotation2d getRoll(){
        return Rotation2d.fromRadians(gyroValues.getX());
    }

    
    public Rotation3d getRotation3d() {
        return gyroValues;
    }

    public void setYaw(Rotation2d rotation){
        gyro.resetYaw();
        yawOffset = new Rotation2d(UnitConversions.degreesToRadians(rotation.getDegrees() + permaOffset));
    }

    public void setPitch(Rotation2d rotation){
        pitchOffset = rotation;
    }

    public void setRoll(Rotation2d rotation){
        rollOffset = rotation;
    }
    

    public void setRotation3d(Rotation3d rotation){
        yawOffset = rotation.toRotation2d();
        pitchOffset = Rotation2d.fromRadians(rotation.getY());
        rollOffset = Rotation2d.fromRadians(rotation.getX());
    }

    public void invertYaw(boolean isCCW){
        yawInversion = isCCW
            ? -1
            : 1;
    }

    public void invertPitch(boolean isCCW){
        pitchInversion = isCCW
            ? 1
            : -1;
    }

    public void invertRoll(boolean isCCW){
        rollInversion = isCCW
            ? 1
            : -1;
    }

    @Override
    public void update(){
        double yaw, pitch, roll;

        yaw = gyro.getYaw().get().in(Degrees) + yawOffset.getDegrees();
        pitch = gyro.getPitch().get().in(Degrees) + pitchOffset.getDegrees();
        roll = gyro.getRoll().get().in(Degrees) + rollOffset.getDegrees();
        yaw = UnitConversions.degreesToRadians(limitNumbers(yaw));
        pitch = UnitConversions.degreesToRadians(limitNumbers(pitch));
        roll = UnitConversions.degreesToRadians(limitNumbers(roll));
        gyroValues = new Rotation3d(roll * rollInversion, pitch * pitchInversion, yaw * yawInversion);
    }

    private double limitNumbers(double unlimitedValue){
        if(unlimitedValue > 180){
            unlimitedValue = -180 + (unlimitedValue % 180);
        }else if(unlimitedValue < -180){
            unlimitedValue = 180 + (unlimitedValue % -180);
        }
        return unlimitedValue;
    }


}
