package frc.robot;

import choreo.trajectory.SwerveSample;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.FieldConstants;
import frc.robot.util.AllianceUtil;
import frc.robot.util.Logger;

import com.studica.frc.Navx;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import java.util.ArrayList;
import java.util.List;
import org.photonvision.EstimatedRobotPose;

public class Drive {
    private final StructArrayPublisher<SwerveModuleState> publisher = NetworkTableInstance.getDefault().getTable("logs")
    .getStructArrayTopic("Drive/CurrentSwerveModuleStates", SwerveModuleState.struct).publish();

    public static final double SWERVE_DIST_FROM_CENTER = Units.feetToMeters(27.0 / 24.0);
    public static final Translation2d centerLocation = new Translation2d(0, 0);
    public static final Translation2d frontLeftLocation = new Translation2d(
        SWERVE_DIST_FROM_CENTER,
        SWERVE_DIST_FROM_CENTER
    );
    public static final Translation2d frontRightLocation = new Translation2d(
        SWERVE_DIST_FROM_CENTER,
        -SWERVE_DIST_FROM_CENTER
    );
    public static final Translation2d backLeftLocation = new Translation2d(
        -SWERVE_DIST_FROM_CENTER,
        SWERVE_DIST_FROM_CENTER
    );
    public static final Translation2d backRightLocation = new Translation2d(
        -SWERVE_DIST_FROM_CENTER,
        -SWERVE_DIST_FROM_CENTER
    );

    public static SwerveDriveKinematics swerveDriveKinematics;

    private static SwerveModule frontLeft;
    private static SwerveModule frontRight;
    private static SwerveModule backLeft;
    private static SwerveModule backRight;

    // on-the-fly drive variables
    private final double ROBOT_MASS_KG = 37; // robot mass in kilograms (for pathPlanner)
    private final double ROBOT_MOI = 3.5; // robot moment of inertia, from the cad so approximate (for pathPlanner)
    private PathPlannerPath otfPath; // OTF means on-the-fly
    private PathPlannerTrajectory otfTrajectory;
    private boolean otfFirstTime = true;
    private Timer otfTimer;
    private RobotConfig robotConfig;

    // AprilTag PID controllers
    private PIDController otfStrafePID;
    private PIDController otfForwardPID;
    private PIDController otfRotatePID;
    private PIDController choreoRotatePID;

    // OTF PID values
    private final double OTF_S_P = 8;
    private final double OTF_S_I = 0;
    private final double OTF_S_D = 2;
    private final double OTF_S_I_RANGE = 0;
    private final double OTF_S_I_ZONE = 0;

    private final double OTF_F_P = 8;
    private final double OTF_F_I = 0;
    private final double OTF_F_D = 2;
    private final double OTF_F_I_RANGE = 0;
    private final double OTF_F_I_ZONE = 0;

    private final double OTF_R_P = 0.1;
    private final double OTF_R_I = 0;
    private final double OTF_R_D = 0;
    private final double OTF_R_I_RANGE = 0;
    private final double OTF_R_I_ZONE = 0;

    private final double CHOREO_R_P = 7; // 1
    private final double CHOREO_R_I = 0;
    private final double CHOREO_R_D = 0.125; // 0.00125
    private final double CHOREO_R_I_RANGE = 0;
    private final double CHOREO_R_I_ZONE = 0;

    private final double OTF_SF_TOLERANCE = 0.08;
    private final double OTF_R_TOLERANCE = 5;
    private final double CHOREO_R_TOLERANCE = Units.degreesToRadians(5);

    private PIDController rotatePID;
    private final double ROTATE_P = 0.02;
    private final double ROTATE_I = 0.0;
    private final double ROTATE_D = 0.001;

    private final double MAX_WHEEL_POWER = 1;

    // Standard deviations (trust values) for encoders and April Tags
    // The lower the numbers the more trustworthy the prediction from that source is
    private final Vector<N3> ENCODER_STD_DEV = VecBuilder.fill(0.03, 0.03, 0.025);
    private final Vector<N3> BUMP_STD_DEV = VecBuilder.fill(0.05, 0.05, 0.045);

    private static SwerveDrivePoseEstimator aprilTagsEstimator;

    private static Pose2d currPose = new Pose2d();

    // private AHRS ahrs;
    private static Navx navx;
    private final int NAVX_CAN_ID = 3;

    public static enum PositionState {
        HOME,
        TRENCH,
        MID,
        AWAY
    }

    public Drive() {

        swerveDriveKinematics = new SwerveDriveKinematics(
            frontLeftLocation,
            frontRightLocation,
            backLeftLocation,
            backRightLocation
        );

        frontLeft = new SwerveModule(14, 15, true);
        frontRight = new SwerveModule(16, 17, false);
        backLeft = new SwerveModule(12, 13, true);
        backRight = new SwerveModule(10, 11, false);

        rotatePID = new PIDController(ROTATE_P, ROTATE_I, ROTATE_D);
        rotatePID.enableContinuousInput(-180, 180);

        // Strafe PID for OTF drive
        otfStrafePID = new PIDController(OTF_S_P, OTF_S_I, OTF_S_D);
        otfStrafePID.setTolerance(OTF_SF_TOLERANCE);
        otfStrafePID.setIntegratorRange(-OTF_S_I_RANGE, OTF_S_I_RANGE);
        otfStrafePID.setIZone(OTF_S_I_ZONE);

        // Forward PID for OTF drive
        otfForwardPID = new PIDController(OTF_F_P, OTF_F_I, OTF_F_D);
        otfForwardPID.setTolerance(OTF_SF_TOLERANCE);
        otfForwardPID.setIntegratorRange(-OTF_F_I_RANGE, OTF_F_I_RANGE);
        otfForwardPID.setIZone(OTF_F_I_ZONE);

        // Rotate PID for OTF drive
        otfRotatePID = new PIDController(OTF_R_P, OTF_R_I, OTF_R_D);
        otfRotatePID.setTolerance(OTF_R_TOLERANCE);
        otfRotatePID.setIntegratorRange(-OTF_R_I_RANGE, OTF_R_I_RANGE);
        otfRotatePID.setIZone(OTF_R_I_ZONE);
        otfRotatePID.enableContinuousInput(-180, 180);

        choreoRotatePID = new PIDController(CHOREO_R_P, CHOREO_R_I, CHOREO_R_D);
        choreoRotatePID.setTolerance(CHOREO_R_TOLERANCE);
        choreoRotatePID.setIntegratorRange(-CHOREO_R_I_RANGE, CHOREO_R_I_RANGE);
        choreoRotatePID.setIZone(CHOREO_R_I_ZONE);
        choreoRotatePID.enableContinuousInput(-Math.PI, Math.PI);

        otfTimer = new Timer();

        // encoderEstimator = new SwerveDriveOdometry(
        //     swerveDriveKinematics,
        //     initialRotation,
        //     initialPosition,
        //     new Pose2d(0, 0, new Rotation2d(0))
        // );



        robotConfig = new RobotConfig(
            ROBOT_MASS_KG,
            ROBOT_MOI,
            SwerveModule.swerveModuleConfig,
            frontLeftLocation,
            frontRightLocation,
            backLeftLocation,
            backRightLocation
        );

        otfTimer.restart();
    }

    public void teleopDrive(
        double forwardPowerFwdPos,
        double strafePowerLeftPos,
        double rotatePowerCcwPos,
        boolean fieldDrive
    ) {
        /*
         * FieldRelativeSpeeds:
         *  Positive for away from alliance wall
         *  Positive for left from alliance wall
         *  Positive for counter clockwise
         *  0 for facing down the field, counter clockwise positive
         * ChassisSpeeds:
         *  Positive for forward (forwardPower)
         *  Positive for left (strafePower)
         *  Positive for counter clockwise (rotatePower)
         */
        SwerveModuleState[] swerveModuleStates = swerveDriveKinematics.toSwerveModuleStates(
            new ChassisSpeeds(forwardPowerFwdPos, strafePowerLeftPos, rotatePowerCcwPos)
        );

        SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, MAX_WHEEL_POWER);

        setModuleStates(swerveModuleStates, true);
    }

    /**
     * <p> Drive in teleop, either relative to the robot or the field
     * <p> Allows a center of rotation different from the center of the robot
     * @param forwardPower Positive goes forward
     * @param strafePower Positive goes right
     * @param rotatePower Positive is counter clockwise (might be clockwise)
     * @param fieldDrive Whether to drive with field relative speeds
     * @param centerOfRotation The offset for the center of rotation (in meters)
     */
    public void teleopDrive(
        double forwardPower,
        double strafePower,
        double rotatePower,
        Translation2d centerOfRotation
    ) {
        /*
         * FieldRelativeSpeeds:
         *  Positive for away from alliance wall
         *  Positive for left from alliance wall
         *  Positive for counter clockwise
         *  0 for facing down the field, counter clockwise positive
         * ChassisSpeeds:
         *  Positive for forward (forwardPower)
         *  Positive for left (strafePower)
         *  Positive for counter clockwise (rotatePower) (might be clockwise)
         */

        // System.out.println("fwd" + forwardPower + " ---- strf" + strafePower*-1 + " ---- rot:" + rotatePower);

        SwerveModuleState[] swerveModuleStates = swerveDriveKinematics.toSwerveModuleStates(
            new ChassisSpeeds(forwardPower, strafePower, rotatePower),
            centerOfRotation
        );

        SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, MAX_WHEEL_POWER);

        // The SwerveModuleStates array index used must match the order from the SwerveDriveKinematics instantiation
        setModuleStates(swerveModuleStates, true);
    }

    /**
     * Drives using velocities instead of a -1 to 1 value, either relative to the robot or the field. Check SwerveModule.java for max velocity.
     * (this actually uses the odometry instead of the AHRS so it is consistently facing one direction)
     * @param forwardMPS Positive goes forward or towards the opposite alliance wall
     * @param strafeMPS Positive goes right or towards your alliance's right wall
     * @param rotateDPS Positive is counter clockwise (might be clockwise actually)
     * @param fieldDrive Whether to drive with field relative speeds
     * @param isRedAlliance Whether the robot is on the red alliance or not. Set to false if using for autonomous. (if true, changes robot rotation by 180 degrees so it is facing the other way)
     */
    public void velocityDrive(
        double forwardMPS,
        double strafeMPS,
        double rotateDPS,
        boolean fieldDrive,
        boolean isRedAlliance
    ) {
        /*
         * FieldRelativeSpeeds:
         *  Positive for away from your alliance wall
         *  Positive for away from your alliance's right wall
         *  Positive for counter clockwise
         *  0 for facing down the field, counter clockwise positive
         * ChassisSpeeds:
         *  Positive for forward, in meters per second (strafeMPS)
         *  Positive for left, in meters per second (strafeMPS)
         *  Positive for counter clockwise rotation in degrees per second (rotateDPS)
         */
        ChassisSpeeds robotSpeeds = new ChassisSpeeds(
            forwardMPS / SwerveModule.MAX_DRIVE_VEL_MPS,
            strafeMPS / SwerveModule.MAX_DRIVE_VEL_MPS,
            rotateDPS / SwerveModule.MAX_ROTATE_VEL_DPS // TODO retune auton PIDs
        );


        SwerveModuleState[] swerveModuleStates = swerveDriveKinematics.toSwerveModuleStates(robotSpeeds);

        SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, MAX_WHEEL_POWER);

        setModuleStates(swerveModuleStates, true);
    }

    public void otfReset() {
        otfFirstTime = true;
    }


    public void printSwerveState() {
        publisher.set(new SwerveModuleState[] {
            frontLeft.getModuleState(), frontRight.getModuleState(), 
            backLeft.getModuleState(), backRight.getModuleState()
        });

        // Logger.logStruct(
        //     "Drive/CurrentVelocity",  
        //     new ChassisSpeeds(getVelocity().getX(), getVelocity().getY(), getVelocity().getRotation().getRadians())
        // );
    }

    /**
     * Rotation of the robot from pose adjusted for which alliance you are on; 
     * a 0 degree rotation for a blue alliance robot is a 180 degree rotation for a red alliance robot.
     * @return Current alliance-adjusted robot rotation in degrees.
     */

    public void stopWheels() {
        frontLeft.setDriveMotorPower(0.0);
        frontLeft.setRotateMotorPower(0.0);

        frontRight.setDriveMotorPower(0.0);
        frontRight.setRotateMotorPower(0.0);

        backLeft.setDriveMotorPower(0.0);
        backLeft.setRotateMotorPower(0.0);

        backRight.setDriveMotorPower(0.0);
        backRight.setRotateMotorPower(0.0);
    }

    /**
     * Crosses the wheels and makes the robot impossible to move.
     */
    public void lockWheels() {
        frontLeft.setDesiredState(new SwerveModuleState(0, new Rotation2d(Math.PI / 4)), false);
        frontRight.setDesiredState(new SwerveModuleState(0, new Rotation2d(-Math.PI / 4)), false);
        backLeft.setDesiredState(new SwerveModuleState(0, new Rotation2d(-Math.PI / 4)), false);
        backRight.setDesiredState(new SwerveModuleState(0, new Rotation2d(Math.PI / 4)), false);
    }

    /**
     * Sets module state
     * @param moduleStates Input module states
     * @param optimize Whether to optimize the state or use absolute positions
     */
    public void setModuleStates(SwerveModuleState[] moduleStates, boolean optimize) {
        frontLeft.setDesiredState(moduleStates[0], optimize);
        frontRight.setDesiredState(moduleStates[1], optimize);
        backLeft.setDesiredState(moduleStates[2], optimize);
        backRight.setDesiredState(moduleStates[3], optimize);
    }

    /**
     * @return A SwerveModulePosition[] containing each module's current position.
     */
    public SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            frontLeft.getModulePosition(),
            frontRight.getModulePosition(),
            backLeft.getModulePosition(),
            backRight.getModulePosition(),
        };
    }

    public Translation2d getCenterOfRotation(double rotatePowerCcwPos, double rightStickY) {
        Translation2d centerOfRotation = centerLocation;

        if (rightStickY >= 0.9) {
            if (rotatePowerCcwPos < 0) {
                centerOfRotation = frontRightLocation;
            } else if (rotatePowerCcwPos > 0) {
                centerOfRotation = Drive.frontLeftLocation;
            } else {
                centerOfRotation = Drive.centerLocation;
            }
        } else if (rightStickY <= -0.9) {
            if (rotatePowerCcwPos < 0) {
                centerOfRotation = Drive.backRightLocation;
            } else if (rotatePowerCcwPos > 0) {
                centerOfRotation = Drive.backLeftLocation;
            } else {
                centerOfRotation = Drive.centerLocation;
            }
        } else {
            centerOfRotation = Drive.centerLocation;
        }

        return centerOfRotation;
    }

    public void log() {
        SmartDashboard.putNumber("currents/fl drive current",  frontLeft.getInputCurrents()[0]);
        SmartDashboard.putNumber("currents/fl rotate current",  frontLeft.getInputCurrents()[1]);
        SmartDashboard.putNumber("currents/fr drive current",  frontRight.getInputCurrents()[0]);
        SmartDashboard.putNumber("currents/fr rotate current",  frontRight.getInputCurrents()[1]);
        SmartDashboard.putNumber("currents/bl drive current",  backLeft.getInputCurrents()[0]);
        SmartDashboard.putNumber("currents/bl rotate current",  backLeft.getInputCurrents()[1]);
        SmartDashboard.putNumber("currents/br drive current",  backRight.getInputCurrents()[0]);
        SmartDashboard.putNumber("currents/br rotate current",  backRight.getInputCurrents()[1]);

        Robot.totalCurrent += SmartDashboard.getNumber("currents/fl drive current",  frontLeft.getInputCurrents()[0]);
        Robot.totalCurrent += SmartDashboard.getNumber("currents/fl rotate current",  frontLeft.getInputCurrents()[1]);
        Robot.totalCurrent += SmartDashboard.getNumber("currents/fr drive current",  frontRight.getInputCurrents()[0]);
        Robot.totalCurrent += SmartDashboard.getNumber("currents/fr rotate current",  frontRight.getInputCurrents()[1]);
        Robot.totalCurrent += SmartDashboard.getNumber("currents/bl drive current",  backLeft.getInputCurrents()[0]);
        Robot.totalCurrent += SmartDashboard.getNumber("currents/bl rotate current",  backLeft.getInputCurrents()[1]);
        Robot.totalCurrent += SmartDashboard.getNumber("currents/br drive current",  backRight.getInputCurrents()[0]);
        Robot.totalCurrent += SmartDashboard.getNumber("currents/br rotate current",  backRight.getInputCurrents()[1]);
    }
}