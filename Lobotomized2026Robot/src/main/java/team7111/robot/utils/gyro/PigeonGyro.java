package team7111.robot.utils.gyro;

import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;

public class PigeonGyro implements GenericGyro {
    private Pigeon2 gyro;

    private Rotation3d gyroValues = new Rotation3d();

    private Rotation2d yawOffset = Rotation2d.kZero;
    private Rotation2d rollOffset = Rotation2d.kZero;
    private Rotation2d pitchOffset = Rotation2d.kZero;

    private Pigeon2Configuration config = new Pigeon2Configuration();

    private double yawInversion = 1;
    private double pitchInversion = 1;
    private double rollInversion = 1;

    public PigeonGyro(int id) {
        gyro = new Pigeon2(id);
    }

    public PigeonGyro(int id, Rotation3d offsets) {

        gyro = new Pigeon2(id);
        
        yawOffset = Rotation2d.fromRadians(offsets.getZ());
        rollOffset = Rotation2d.fromRadians(offsets.getX());
        pitchOffset = Rotation2d.fromRadians(offsets.getY());

        config.MountPose.MountPosePitch = pitchOffset.getDegrees();
        config.MountPose.MountPoseRoll = rollOffset.getDegrees();
        config.MountPose.MountPoseYaw = yawOffset.getDegrees();

        
    }

    public PigeonGyro(int id, String canbus) {
        gyro = new Pigeon2(id, canbus);
    }
    
    public Rotation2d getYaw() {
        return Rotation2d.fromRadians(gyroValues.getZ());
    }

   
    public Rotation2d getPitch() {
        return Rotation2d.fromRadians(gyroValues.getY());
    }

    
    public Rotation2d getRoll() {
        return Rotation2d.fromRadians(gyroValues.getX());
    }


    public Rotation3d getRotation3d() {
        return gyroValues;
    }

   //*Offset in degrees for the Yaw */
    public void setYaw(Rotation2d offset) {
        yawOffset = offset;
    }

    /**Offset in degrees for the Pitch
     */
    public void setPitch(Rotation2d offset) {
        pitchOffset = offset;
    }

    /**Sets the offset for the Roll axis
     */
    public void setRoll(Rotation2d offset) {
       rollOffset = offset;
    }

    
    public void setRotation3d(Rotation3d value) {
       gyroValues = value;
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

    public void update(){
            double yaw, pitch, roll;

            yaw = gyro.getYaw().getValueAsDouble() + yawOffset.getDegrees();
            pitch = gyro.getPitch().getValueAsDouble() + pitchOffset.getDegrees();
            roll = gyro.getRoll().getValueAsDouble() + rollOffset.getDegrees();
            yaw = Units.degreesToRadians(limitNumbers(yaw));
            pitch = Units.degreesToRadians(limitNumbers(pitch));
            roll = Units.degreesToRadians(limitNumbers(roll));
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
