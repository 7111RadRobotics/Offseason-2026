package team7111.robot.subsystems;

import java.util.List;
import java.util.function.DoubleSupplier;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.Kinematics;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.networktables.GenericEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.tunable.Selectable;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import org.wpilib.drive.RobotDriveBase;
import team7111.lib.pathfinding.*;
import team7111.robot.Constants;
import team7111.robot.Constants.SwerveConstants;
import team7111.robot.utils.SwerveModule;
import team7111.robot.utils.gyro.NavXGyro;
import team7111.robot.utils.gyro.PigeonGyro;
import team7111.robot.utils.gyro.SimSwerveGyro;
import team7111.robot.utils.gyro.GenericGyro;

public class Swerve extends SubsystemBase {
    private final SwerveModule[] modules;

    private final SwerveDrivePoseEstimator swerveOdometry;
    private Field2d field = new Field2d();

    private final GenericGyro gyro;
    private SwerveModuleVelocity[] states = new SwerveModuleVelocity[]{};

    private StructArrayPublisher<SwerveModuleVelocity> commandedStatePublisher = 
            NetworkTableInstance.getDefault().getStructArrayTopic("Commanded Swerve States", SwerveModuleVelocity.struct).publish();
    private StructArrayPublisher<SwerveModuleVelocity> actualStatePublisher = 
            NetworkTableInstance.getDefault().getStructArrayTopic("Actual Swerve States", SwerveModuleVelocity.struct).publish();
    private StructPublisher<Pose2d> robotPosePublisher = 
            NetworkTableInstance.getDefault().getStructTopic("Robot Pose", Pose2d.struct).publish();
    
    private PathMaster pathMaster = null;

    private SwerveState currentSwerveState = SwerveState.manual;

    private Path path = null;

    private boolean isDriveFieldRelative;

    private DoubleSupplier joystickYTranslation = () -> 0;
    private DoubleSupplier joystickXTranslation = () -> 0;
    private DoubleSupplier joystickYaw = () -> 0;

    private double snapAngleSetpoint = 45;
    private PIDController snapAnglePID;

    private PIDController gamepieceAnglePID;
    private double gamepieceYaw = 0;

    /** X velocity of the robot relative to itself */
    private double robotXVelocity;
    /** Y velocity of the robot relative to itself */
    private double robotYVelocity;
    /** Rotation velocity of the robot, CW positive */
    private double rotationVelocity;

    private SwerveDriveKinematics kinematics;

    private final double controllerDeadzone = 0.0;

    public enum SwerveState{
        initializePath,
        runPath,
        manual,
        stationary,
        snapAngle,
    };

    public Swerve() {
        modules = new SwerveModule[] {
            new SwerveModule(0, SwerveConstants.drivebaseConfig.moduleTypes[0]),
            new SwerveModule(1, SwerveConstants.drivebaseConfig.moduleTypes[1]),
            new SwerveModule(2, SwerveConstants.drivebaseConfig.moduleTypes[2]),
            new SwerveModule(3, SwerveConstants.drivebaseConfig.moduleTypes[3]),
        };

        gyro = RobotBase.isReal()
            ? new NavXGyro(Constants.SwerveConstants.gyroId)
            : new SimSwerveGyro();
        gyro.invertYaw(true);
        zeroGyro();



        pathMaster = new PathMaster(this::getPose, () -> getYaw());
        // Senior frog PID
        /*pathMaster.setTranslationPID(3, 0.015215, 0.1012);
        pathMaster.setRotationPID(0.1425, 0.000, 0.00240225);*/

       pathMaster.setTranslationPID(15, 0.05, 0.001);
        pathMaster.setRotationPID(0.22, 0.0001, 0.02);
        pathMaster.setInversions(false, false, RobotBase.isSimulation(), false);

        
        swerveOdometry = new SwerveDrivePoseEstimator(SwerveConstants.kinematics, getYaw(), 
            getPositions(), new Pose2d(4.635 - UnitConversions.feetToMeters(20), 4.034536, Rotation2d.fromDegrees(0)));
        
        snapAnglePID = Constants.SwerveConstants.snapAnglePID;
        gamepieceAnglePID = new PIDController(0.01, 0, 0);

        Telemetry.log("SnapAngle P", 0.25);
        Telemetry.log("SnapAngle I", 0.0);
        Telemetry.log("SnapAngle D", 0.002);

        //Velocity kinematics object
        kinematics = SwerveConstants.kinematics;
        
        
    }

    @Override 
    public void periodic() {

        
        Telemetry.log("Snap angle", snapAngleSetpoint);

        Telemetry.log("Rotation", getYaw().getDegrees());

        Tunables.publish(getName(), snapAnglePID);

        gyro.update();
        swerveOdometry.update(getYaw(), getPositions());
        commandedStatePublisher.set(states);

        for(SwerveModule mod : modules){
            Telemetry.log("Mod " + mod.moduleNumber + " Cancoder", mod.getEncoder().getDegrees());
            Telemetry.log("Mod " + mod.moduleNumber + " Integrated", mod.getPosition().angle.getDegrees());
            Telemetry.log("Mod " + mod.moduleNumber + " Velocity MPS", mod.getVelocity() * SwerveConstants.wheelCircumference);
            Telemetry.log("Mod " + mod.moduleNumber + " Drive Rotations", mod.getVelocity());
        }
        Telemetry.log("Gyro Yaw", getYaw().getDegrees());

        field.setRobotPose(getPose());
        Telemetry.log("Field", field);
        robotPosePublisher.set(getPose());

        actualStatePublisher.set(getStates());

        manageSwerveState();

        Telemetry.log("swerveState", currentSwerveState.name());

        if(MatchState.getAlliance().isPresent()){
            pathMaster.useAllianceFlipping(MatchState.getAlliance().get() == Alliance.RED, false);
        }

        Telemetry.log("X speed", robotXVelocity);
        Telemetry.log("Y speed", robotYVelocity);
    }

    public void simulationPeriodic(){
        for (SwerveModule mod : modules) {
            mod.module.update();
        }
    }

    public void manageSwerveState(){
        switch(currentSwerveState){
            case initializePath:
                if(path == null){
                    setSwerveState(SwerveState.stationary);
                    break;
                }
                pathMaster.initializePath(path);
                setSwerveState(SwerveState.runPath);
                break;
                
            case runPath:
                if(path == null){
                    setSwerveState(SwerveState.initializePath);
                    break;
                }
                if(path.isPathFinished()){
                    setSwerveState(SwerveState.stationary);
                    
                    break;
                }
                pathMaster.periodic(path);
                ChassisVelocities speeds = pathMaster.getPathSpeeds(path, false, true);
                setModuleStates(SwerveConstants.kinematics.toSwerveModuleVelocities(speeds)); 
                if(path.getWaypoints().length == 0){
                    path = null;
                }
                break;

            case manual:
                manual(joystickXTranslation.getAsDouble(), joystickYTranslation.getAsDouble(), joystickYaw.getAsDouble(), isDriveFieldRelative, true, false);
                break;
            case stationary:
                manual(0, 0, 0, false, false, false);
                break;
        
            case snapAngle:
                // Optimize code
                double difference = snapAngleSetpoint - getYaw().getDegrees();
                double simMult = 1.0;
                
                if(difference > 180) {
                    snapAngleSetpoint -= 360;
                } else if(difference < -180) {
                    snapAngleSetpoint += 360;
                }

                manual(joystickXTranslation.getAsDouble(), joystickYTranslation.getAsDouble(), snapAnglePID.calculate(getYaw().getDegrees() * simMult, snapAngleSetpoint), isDriveFieldRelative, false, false);
                break;
           
           
            default:
                break;
        }
    }

    public void manual(double forwardBack, double leftRight, double rotation, boolean isFieldRelative, boolean isAngleJoystick, boolean isOpenLoop){
        // Adding deadzone.
        forwardBack = Math.abs(forwardBack) < controllerDeadzone ? 0 : forwardBack;
        leftRight = Math.abs(leftRight) < controllerDeadzone ? 0 : leftRight;
        if(isAngleJoystick)
            rotation = Math.abs(rotation) < controllerDeadzone ? 0 : rotation;

        double hypot = Math.hypot(leftRight, forwardBack);
        if(Math.abs(hypot) > 1){
            hypot = 1;
        }
        hypot = Math.pow(hypot, 5);
        double theta = Math.atan2(forwardBack, leftRight);

        forwardBack = hypot * Math.sin(theta);
        leftRight = hypot * Math.cos(theta);
        // Converting to m/s
        forwardBack *= SwerveConstants.maxDriveVelocity;
        leftRight *= SwerveConstants.maxDriveVelocity;
        
        if(isAngleJoystick)
            rotation *= SwerveConstants.maxAngularVelocity;

        // Get desired module states.
        ChassisVelocities chassisSpeeds = isFieldRelative
            ? new ChassisVelocities(forwardBack, leftRight, rotation).toRobotRelative(getYaw())
            : new ChassisVelocities(forwardBack, leftRight, rotation);
        
        Telemetry.log("xSpeed", chassisSpeeds.vx);
        Telemetry.log("ySpeed", chassisSpeeds.vy);
        if(RobotState.isFMSAttached()){
            if(MatchState.getAlliance().isPresent()){
                if(MatchState.getAlliance().get().equals(Alliance.RED)){
                    chassisSpeeds.vx *= -1.0;
                    chassisSpeeds.vy *= -1.0;
                }
            }
        }

        SwerveModuleVelocity[] states = SwerveConstants.kinematics.toSwerveModuleVelocities(chassisSpeeds);


        setModuleStates(states, isOpenLoop);

        // Converts module states to chassis speeds
        ChassisVelocities chassisSpeedVelocities = kinematics.toChassisVelocities(
        modules[0].getState(), modules[1].getState(), modules[2].getState(), modules[3].getState());

        robotXVelocity = chassisSpeedVelocities.vx; 
        robotYVelocity = chassisSpeedVelocities.vy;
        rotationVelocity = UnitConversions.radiansToDegrees(chassisSpeedVelocities.omega);
    }

    public void setSwerveState(SwerveState swerveState){
        currentSwerveState = swerveState;
    }

    public SwerveState getSwerveState(){
        return currentSwerveState;
    }
    
    public void setSnapAngle(double snapNumber) {
        snapAngleSetpoint = snapNumber;
    }

    public void setGamepieceYaw(double yaw){
        gamepieceYaw = yaw;
    }

    public void addVisionMeasurement(Pose2d pose, boolean useGyroYaw){
        Rotation2d rotation = useGyroYaw
            ? getYaw()
            : pose.getRotation();
        swerveOdometry.addVisionMeasurement(new Pose2d(pose.getX(), pose.getY(), rotation), Timer.getMonotonicTimestamp());
    }

    public void displayPathPoses(List<Pose2d> poses){
        field.getObject("Auto Path").setPoses(poses);
    }

    /** To be used by auto. Use the drive method during teleop. */
    public void setModuleStates(SwerveModuleVelocity[] states) {
        setModuleStates(states, false);
    }
    /**
     * 
     * @param states
     * An array of states desired
     * @param isOpenLoop
     * boolean containing whether or not robot is open loop
     */
    private void setModuleStates(SwerveModuleVelocity[] states, boolean isOpenLoop) {
        SwerveDriveKinematics.desaturateWheelVelocities(states, SwerveConstants.maxDriveVelocity);
        this.states = states;
        for (int i = 0; i < modules.length; i++) {
            states[i].optimize(modules[i].getAngle());
            states[i].cosineScale(modules[i].getAngle());
            modules[i].setState(states[modules[i].moduleNumber], isOpenLoop);
        }
    }

    public SwerveModuleVelocity[] getStates() {
        SwerveModuleVelocity currentStates[] = new SwerveModuleVelocity[modules.length];
        for (int i = 0; i < modules.length; i++) {
            currentStates[i] = modules[i].getState();
        }
        return currentStates;
    }

    public SwerveModulePosition[] getPositions() {
        SwerveModulePosition currentStates[] = new SwerveModulePosition[modules.length];
        for (int i = 0; i < modules.length; i++) {
            currentStates[i] = modules[i].getPosition();
        }

        return currentStates;
    }

    public Rotation2d getYaw() {
        return gyro.getYaw(); //Rotation2d.fromDegrees(gyro.getYaw());
    }

    public Pose2d getPose() {
        return swerveOdometry.getEstimatedPosition();
    }

    /** Robot relative, X is forward/back, Y is left/Right, rotation is the robot rotation value */
    public Transform2d getVelocity() {
        if(robotXVelocity > 0.2) {
            robotXVelocity = 0;
        }
        if(robotYVelocity > 0.2) {
            robotYVelocity = 0;
        }

        return new Transform2d(robotXVelocity, robotYVelocity, new Rotation2d(rotationVelocity));
    }

    public void resetOdometry(Pose2d pose) {
        pose = new Pose2d(pose.getX(), pose.getY(), getYaw());
        swerveOdometry.resetPosition(getYaw(), getPositions(), pose);
    }

    public void setJoysickInputs(DoubleSupplier joystickYTranslation, DoubleSupplier joystickXTranslation, DoubleSupplier joystickYaw){
        this.joystickXTranslation = joystickXTranslation;
        this.joystickYTranslation = joystickYTranslation;
        this.joystickYaw = joystickYaw;
    }

    public void setDriveFieldRelative(boolean isFieldRelative){
        isDriveFieldRelative = isFieldRelative;
    }

    public void zeroGyro() {
        gyro.setYaw(Rotation2d.ZERO);
        
    }

    

    public void setPath(Path path){
        this.path = path;
    }

   
}
