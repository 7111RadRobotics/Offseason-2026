package team7111.robot.subsystems;

import java.util.function.BooleanSupplier;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import org.wpilib.command2.SubsystemBase;

public class Field extends SubsystemBase {
    
    private BooleanSupplier isRedAlliance;

    public Field(BooleanSupplier isRedAlliance){
        this.isRedAlliance = isRedAlliance;
    }

   

    
}
