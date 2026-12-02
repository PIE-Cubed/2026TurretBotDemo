package frc.robot;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.config.EncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.InterpolatingMatrixTreeMap;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N4;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.FieldConstants;
import frc.robot.Drive.PositionState;
import frc.robot.util.AllianceUtil;
import frc.robot.util.Logger;

/**
 * chud shooter class
 */
public class Shooter {

    private Turret leftTurret;
    private final Transform2d leftTurretOffset = new Transform2d(
        Units.inchesToMeters(-4.75), Units.inchesToMeters(6.562500), Rotation2d.kZero);
    private Turret rightTurret;
    private final Transform2d rightTurretOffset = new Transform2d(
        Units.inchesToMeters(-4.75), Units.inchesToMeters(-6.562500), Rotation2d.kZero);

    private SparkFlex leftMotor;
    private SparkBaseConfig leftMotorConfig;

    private SparkFlex rightMotor;
    private SparkBaseConfig rightMotorConfig;

    private SparkMax leftHoodMotor;
    private SparkBaseConfig leftHoodMotorConfig;
    
    private SparkMax rightHoodMotor;
    private SparkBaseConfig rightHoodMotorConfig;

    private RelativeEncoder leftMotorEncoder;
    private EncoderConfig leftMotorEncoderConfig;
    private RelativeEncoder rightMotorEncoder;
    private EncoderConfig rightMotorEncoderConfig;
    private RelativeEncoder leftHoodEncoder;
    private EncoderConfig leftHoodEncoderConfig;
    private RelativeEncoder rightHoodEncoder;
    private EncoderConfig rightHoodEncoderConfig;

    private PIDController leftPIDController;
    private PIDController rightPIDController;
    private SparkClosedLoopController rightInbuiltPIDController;
    private SparkClosedLoopController leftInbuiltPIDController;
    private PIDController leftHoodPIDController;
    private PIDController rightHoodPIDController;

    private boolean leftHoodZeroed = false;
    private boolean rightHoodZeroed = false;
    private final double HOOD_ZEROING_VOLTAGE = -3;
    private final double HOOD_ZEROING_MAX_CURRENT = 10;

    // Motor IDs
    private final int LEFT_TURRET_MOTOR_ID = 45;
    private final int RIGHT_TURRET_MOTOR_ID = 44;
    private final int LEFT_HOOD_MOTOR_ID = 43;
    private final int RIGHT_HOOD_MOTOR_ID = 42;
    private final int LEFT_MOTOR_ID = 41;
    private final int RIGHT_MOTOR_ID = 40;

    private final int LEFT_TURRET_ENCODER_CHANNEL = 0;
    private final int RIGHT_TURRET_ENCODER_CHANNEL = 1;

    private final double LEFT_TURRET_ENCODER_OFFSET = 0.9672; // 0 to 1
    private final double RIGHT_TURRET_ENCODER_OFFSET = 0.5193; // 0 to 1

    // PID Values
    private       double LEFT_F = 0.00192;
    private final double LEFT_P = 0.0032;
    private final double LEFT_I = 0.0;
    private final double LEFT_D = 0.00017;
    private final double LEFT_TOLERANCE = 100.0;

    private       double RIGHT_F = 0.00187;
    private final double RIGHT_P = 0.003;
    private final double RIGHT_I = 0.0;
    private final double RIGHT_D = 0.00015;
    private final double RIGHT_TOLERANCE = 100.0;

    private final double LEFT_HOOD_P = 0.5;
    private final double LEFT_HOOD_I = 0.0;
    private final double LEFT_HOOD_D = 0.01;
    private final double RIGHT_HOOD_P = 0.5;
    private final double RIGHT_HOOD_I = 0.0;
    private final double RIGHT_HOOD_D = 0.01;
    private final double HOOD_TOLERANCE = 0.25;
    private static final double HOOD_SOFT_STOP_ZONE_DEG = 1.25;

    private final double HOOD_MIN_ANGLE_DEG = 0;
    private final double HOOD_MAX_ANGLE_DEG = 20.25;
    private final double HOOD_STOW_ANGLE_DEG = 0;

    private final double LEFT_TURRET_P = 0.55;
    private final double LEFT_TURRET_I = 0;
    private final double LEFT_TURRET_D = 0.012;
    private final double LEFT_TURRET_TOLERANCE = 1;

    private final double RIGHT_TURRET_P = 0.55;
    private final double RIGHT_TURRET_I = 0;
    private final double RIGHT_TURRET_D = 0.012;
    private final double RIGHT_TURRET_TOLERANCE = 1;

    private double leftDistAdjust = 0;
    private double rightDistAdjust = 0;

    private int atTargetRPMCount = 0;

    private final double REST_RPM = 2200;

    private static final double HOOD_ENCODER_CONVERSION = 20.0 / 214.0 * 360.0 / 12.0;

    private final InterpolatingMatrixTreeMap<Double, N4, N1> distMapMeters = new InterpolatingMatrixTreeMap<>();

    public static enum TurretStatus {
        LEFT_OFF_TARGET,
        RIGHT_OFF_TARGET,
        BOTH_OFF_TARGET,
        ON_TARGET
    }

    /**
     * I love my chud son Terry the Turret bot :D
     */
    public Shooter() {
        // last recorded on 4/29/2026
        // key = distance to the center of the robot in meters, vector = RPM (left), angle (left), RPM (right), angle (right)
        distMapMeters.put(Units.inchesToMeters(0.0), VecBuilder.fill(2640, 6.25, 2640, 6.25)); 
        //                   ^^ not an actual measurement, meant as a crutch for bad odometry ^^

        distMapMeters.put(Units.inchesToMeters(0.0 + 45.25 /* 45.25 */),  VecBuilder.fill(  2640, 6.25,    2640, 6.25));
        distMapMeters.put(Units.inchesToMeters(12.0 + 45.25 /* 57.25 */),  VecBuilder.fill( 2650, 8.25,    2650, 8.25));
        distMapMeters.put(Units.inchesToMeters(24.0 + 45.25 /* 69.25 */),  VecBuilder.fill( 2665, 10.25,   2665, 10.25));
        distMapMeters.put(Units.inchesToMeters(36.0 + 45.25 /* 81.25 */),  VecBuilder.fill( 2680, 12.0,    2680, 12.0));
        distMapMeters.put(Units.inchesToMeters(48.0 + 45.25 /* 93.25 */),  VecBuilder.fill( 2705, 13.5,    2705, 13.5));
        distMapMeters.put(Units.inchesToMeters(60.0 + 45.25 /* 105.25 */), VecBuilder.fill( 2745, 15.0,    2745, 15.0));
        distMapMeters.put(Units.inchesToMeters(72.0 + 45.25 /* 117.25 */), VecBuilder.fill( 2840, 16.5,    2840, 16.5));
        distMapMeters.put(Units.inchesToMeters(84.0 + 45.25 /* 129.25 */), VecBuilder.fill( 2960, 18.0,    2960, 18.0));
        distMapMeters.put(Units.inchesToMeters(96.0 + 45.25 /* 141.25 */), VecBuilder.fill( 3090, 20.25,   3090, 20.25));
        distMapMeters.put(Units.inchesToMeters(108.0 + 45.25 /* 153.25 */), VecBuilder.fill(3235, 21.5,    3235, 21.5)); // max angle
        // distMapMeters.put(Units.inchesToMeters(120.0 + 45.25 /* 165.25 */), VecBuilder.fill(3403, 24.86,   3403, 24.86)); // extrapolated
        // distMapMeters.put(Units.inchesToMeters(132.0 + 45.25 /* 177.25 */), VecBuilder.fill(3601, 27.34,   3601, 27.34)); // extrapolated
        // distMapMeters.put(Units.inchesToMeters(144.0 + 45.25 /* 189.25 */), VecBuilder.fill(3835, 29.94,   3835, 29.94)); // extrapolated
        // distMapMeters.put(Units.inchesToMeters(156.0 + 45.25 /* 201.25 */), VecBuilder.fill(4109, 32.66,   4109, 32.66)); // extrapolated
        // distMapMeters.put(Units.inchesToMeters(168.0 + 45.25 /* 213.25 */), VecBuilder.fill(4428, 35.50,   4428, 35.50)); // extrapolated
        distMapMeters.put(Units.inchesToMeters(-1.0 /* short pass */), VecBuilder.fill(3300, 21.5, 3300, 21.5));
        distMapMeters.put(Units.inchesToMeters(-2.0 /* long pass */), VecBuilder.fill(4500, 24.0, 4500, 21.5)); // guess

        // initialize turrets
        leftTurret = new Turret(
            LEFT_TURRET_MOTOR_ID, LEFT_TURRET_ENCODER_CHANNEL, LEFT_TURRET_ENCODER_OFFSET,
            leftTurretOffset, LEFT_TURRET_P, LEFT_TURRET_I, LEFT_TURRET_D, LEFT_TURRET_TOLERANCE
        );

        rightTurret = new Turret(
            RIGHT_TURRET_MOTOR_ID, RIGHT_TURRET_ENCODER_CHANNEL, RIGHT_TURRET_ENCODER_OFFSET,
            rightTurretOffset, RIGHT_TURRET_P, RIGHT_TURRET_I, RIGHT_TURRET_D, RIGHT_TURRET_TOLERANCE
        );

        // initialize flywheel motors
        leftMotor = new SparkFlex(LEFT_MOTOR_ID, MotorType.kBrushless);
        leftMotorConfig = new SparkFlexConfig();

        rightMotor = new SparkFlex(RIGHT_MOTOR_ID, MotorType.kBrushless);
        rightMotorConfig = new SparkFlexConfig();

        // initialize hood motors
        leftHoodMotor = new SparkMax(LEFT_HOOD_MOTOR_ID, MotorType.kBrushless);
        leftHoodMotorConfig = new SparkMaxConfig();

        rightHoodMotor = new SparkMax(RIGHT_HOOD_MOTOR_ID, MotorType.kBrushless);
        rightHoodMotorConfig = new SparkMaxConfig();

        // configure motors
        leftMotorConfig.idleMode(IdleMode.kCoast);
        leftMotorConfig.smartCurrentLimit(80);
        leftMotorConfig.disableFollowerMode();
        leftMotorConfig.inverted(false);
        leftMotorConfig.secondaryCurrentLimit(100);
        leftMotorConfig.encoder.uvwMeasurementPeriod(10).uvwAverageDepth(2);
        leftMotorConfig.closedLoop
            .pid(RIGHT_P/12, RIGHT_I/12, RIGHT_D/12)
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .feedForward.kV(0);

        leftInbuiltPIDController = leftMotor.getClosedLoopController();

        rightMotorConfig.idleMode(IdleMode.kCoast);
        rightMotorConfig.smartCurrentLimit(80);
        rightMotorConfig.disableFollowerMode();
        rightMotorConfig.inverted(false);
        rightMotorConfig.secondaryCurrentLimit(100);
        rightMotorConfig.encoder.uvwMeasurementPeriod(10).uvwAverageDepth(2);
        rightMotorConfig.closedLoop
            .pid(RIGHT_P/12, RIGHT_I/12, RIGHT_D/12)
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .feedForward.kV(0);

        rightInbuiltPIDController = rightMotor.getClosedLoopController();

        leftHoodMotorConfig.idleMode(IdleMode.kBrake);
        leftHoodMotorConfig.smartCurrentLimit(Robot.NEO_550_CURRENT_LIMIT);
        leftHoodMotorConfig.inverted(true);
        leftHoodMotorConfig.disableFollowerMode();

        rightHoodMotorConfig.idleMode(IdleMode.kBrake);
        rightHoodMotorConfig.smartCurrentLimit(Robot.NEO_550_CURRENT_LIMIT);
        rightHoodMotorConfig.inverted(true);
        rightHoodMotorConfig.disableFollowerMode();

        // initialize and configure flywheel encoders
        leftMotorEncoder = leftMotor.getEncoder();
        leftMotorEncoderConfig = new EncoderConfig();
        leftMotorEncoderConfig.positionConversionFactor(1.0);
        leftMotorEncoderConfig.velocityConversionFactor(1.0);
        leftMotorConfig.apply(leftMotorEncoderConfig);

        rightMotorEncoder = rightMotor.getEncoder();
        rightMotorEncoderConfig = new EncoderConfig();
        rightMotorEncoderConfig.positionConversionFactor(1.0);
        rightMotorEncoderConfig.velocityConversionFactor(1.0);
        rightMotorConfig.apply(rightMotorEncoderConfig);

        // initialize and configure hood encoders
        leftHoodEncoder = leftHoodMotor.getEncoder();
        leftHoodEncoderConfig = new EncoderConfig();
        leftHoodEncoderConfig.positionConversionFactor(HOOD_ENCODER_CONVERSION);
        leftHoodMotorConfig.apply(leftHoodEncoderConfig);
        initLeftHood();
        // initLeftHood();

        rightHoodEncoder = rightHoodMotor.getEncoder();
        rightHoodEncoderConfig = new EncoderConfig();
        rightHoodEncoderConfig.positionConversionFactor(HOOD_ENCODER_CONVERSION);
        rightHoodMotorConfig.apply(rightHoodEncoderConfig);
        initRightHood();
        // initRightHood();

        // initialize PID controllers
        leftPIDController = new PIDController(LEFT_P, LEFT_I, LEFT_D);
        leftPIDController.setTolerance(LEFT_TOLERANCE);

        rightPIDController = new PIDController(RIGHT_P, RIGHT_I, RIGHT_D);
        rightPIDController.setTolerance(RIGHT_TOLERANCE);

        leftHoodPIDController = new PIDController(LEFT_HOOD_P, LEFT_HOOD_I, LEFT_HOOD_D);
        leftHoodPIDController.setTolerance(HOOD_TOLERANCE);

        rightHoodPIDController = new PIDController(RIGHT_HOOD_P, RIGHT_HOOD_I, RIGHT_HOOD_D);
        rightHoodPIDController.setTolerance(HOOD_TOLERANCE);

        // apply motor configs
        leftMotor.configure(leftMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
        rightMotor.configure(rightMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
        leftHoodMotor.configure(leftHoodMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
        rightHoodMotor.configure(rightHoodMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
    }

    /**
     * current logging
     */
    public void log() {
        SmartDashboard.putNumber("currents/left hood current",  getInputCurrent(leftHoodMotor));
        SmartDashboard.putNumber("currents/left flywheel current",  getInputCurrent(leftMotor));
        SmartDashboard.putNumber("currents/right hood current", getInputCurrent(rightHoodMotor));
        SmartDashboard.putNumber("currents/right flywheel current", getInputCurrent(rightMotor));
        SmartDashboard.putNumber("currents/left turret current", leftTurret.getMotorCurrent());
        SmartDashboard.putNumber("currents/right turret current", rightTurret.getMotorCurrent());

        Robot.totalCurrent += getInputCurrent(leftHoodMotor);
        Robot.totalCurrent += getInputCurrent(leftMotor);
        Robot.totalCurrent += getInputCurrent(rightHoodMotor);
        Robot.totalCurrent += getInputCurrent(rightMotor);
        Robot.totalCurrent += leftTurret.getMotorCurrent();
        Robot.totalCurrent += rightTurret.getMotorCurrent();
    }

    public void initLeftHood() {
        REVLibError status = REVLibError.kError;
        int attempts = 0;

        while (status != REVLibError.kOk) {
            status = leftHoodEncoder.setPosition(0);
            attempts++;

            if (attempts > 5) {
                System.err.println("Failed to zero left hood");
            }
        }

        System.out.println("Zeroed Left Hood in " + attempts);
    }

    public void initRightHood() {
        REVLibError status = REVLibError.kError;
        int attempts = 0;

        while (status != REVLibError.kOk) {
            status = rightHoodEncoder.setPosition(0);
            attempts++;

            if (attempts > 5) {
                System.err.println("Failed to zero right hood");
            }
        }

        System.out.println("Zeroed Right Hood in " + attempts);
    }

    /**
     * helper function for current logging, extrapolates input current from duty cycle and stator current
     */
    private double getInputCurrent(SparkBase motor) {
        return motor.getOutputCurrent() * Math.abs(motor.getAppliedOutput());
    }

    /**
     * Sets hood and turret encoders to zero. Should only be ran at match start.
     */
    public void zeroTurrets() {
        leftHoodEncoder.setPosition(0);
        rightHoodEncoder.setPosition(0);
        leftTurret.zeroEncoder();
        rightTurret.zeroEncoder();
    }

    /**
     * Nudges each turret encoder by the passed amount.
     */
    public void nudgeTurret(double leftTurretAdjust, double rightTurretAdjust) {
        leftTurret.nudgeEncoder(leftTurretAdjust);
        rightTurret.nudgeEncoder(rightTurretAdjust);
    }

    /**
     * Nudges the shot distance for each turret by the passed ammount.
     */
    public void distAdjust(double leftDistAdjust, double rightDistAdjust) {
        this.leftDistAdjust += this.leftDistAdjust + leftDistAdjust;
        this.rightDistAdjust += this.rightDistAdjust + rightDistAdjust;
    }

    /**
     * weird way of combining distAdjust() and nudgeTurrets() TODO replace this with some better way of compensation
     */
    public void nudgeAim(Translation2d leftAdjust, Translation2d rightAdjust) {
        nudgeTurret(leftAdjust.getX(), rightAdjust.getX());
        distAdjust(leftAdjust.getY(), rightAdjust.getY());

        Logger.logStruct("leftAdjust", leftAdjust);
        Logger.logStruct("rightAdjust", rightAdjust);
    }

    /**
     * Stops both turret motors.
     */
    public void stopTurrets() {
        leftTurret.setTurretMotorVoltage(0);
        rightTurret.setTurretMotorVoltage(0);
    }

    public boolean getLeftTurretOnTarget() {
        return leftTurret.isOnTarget();
    }
    
    public boolean getRightTurretOnTarget() {
        return rightTurret.isOnTarget();
    }

    /**
     * Auto adjust but meant for auto in use cases where SOTM is not necessary.
     */
    public void autoAdjust(boolean hoodUp) {
        autoAdjust(hoodUp, true, Transform2d.kZero, Translation2d.kZero, true, false);
    }

    /**
     * Automatically determines hood angle, wheel RPM, and turret angle for both shooters.
     * @param hoodSafe Whether the hood should be up or stowed down for safety under the trench.
     * @param currentFieldVelocityMPS The current velocity of the robot, in m/s and deg/s.
     * @param currentFieldAccelMeters The current linear acceleration of the robot, in m/s^2.
     * @param fieldDrive Whether the drive input is for field relative or robot relative drive.
     * @param allowPass Whether to aim for passing shots while away from home zone. 
     * All logic for whether to pass or not is handled within this function,
     * the parameter only tells the robot if it is allowed to pass or not.
     */
    public void autoAdjust(boolean hoodSafe, boolean revUp, Transform2d currentFieldVelocityMPS, Translation2d currentFieldAccelMeters, boolean fieldDrive, boolean allowPass) {
        // initialize targetPose, set value later
        Pose2d targetPose = null;
        // get which side of the field you are on for passing
        double y = Drive.getPose().getY();
        // get which part of the field you're on
        PositionState currPositionState = Drive.getPositionState();

        Transform2d acceleratedFieldVelocity = currentFieldVelocityMPS;// .plus(
        //     new Transform2d(currentFieldAccelMeters, Rotation2d.kZero)
        // );

        // TODO figure out how to get the adjusted hub distance better
        double leftDist = leftTurret.getAdjustedHubDistanceMeters(acceleratedFieldVelocity, 1);
        double rightDist = rightTurret.getAdjustedHubDistanceMeters(acceleratedFieldVelocity, 1);

        // if passing is enabled, do passing logic
        if (allowPass) {
            if (currPositionState == PositionState.AWAY) {
                // robot is in opposite alliance zone, do long pass
                leftDist = -2;
                rightDist = -2;
                if (y > 4.04) {
                    // aim at left side
                    if (AllianceUtil.isRedAlliance()) {
                        targetPose = new Pose2d(11.8, 7.3, Rotation2d.kZero);
                    } else {
                        targetPose = new Pose2d(4.8, 7.3, Rotation2d.kZero);
                    }
                } else {
                    // aim at right side
                    if (AllianceUtil.isRedAlliance()) {
                        targetPose = new Pose2d(11.8, 0.75, Rotation2d.kZero);
                    } else {
                        targetPose = new Pose2d(4.8, 0.75, Rotation2d.kZero);
                    }
                }
            } else if (currPositionState == PositionState.MID) {
                // robot is in neutral zone, do short pass
                leftDist = -1;
                rightDist = -1;
                if (y > 4.04) {
                    // aim at left side
                    if (AllianceUtil.isRedAlliance()) {
                        targetPose = new Pose2d(16.0, 6.2, Rotation2d.kZero);
                    } else {
                        targetPose = new Pose2d(1.0, 6.2, Rotation2d.kZero);
                    }
                } else {
                    // aim at right side
                    if (AllianceUtil.isRedAlliance()) {
                        targetPose = new Pose2d(16.0, 1.9, Rotation2d.kZero);
                    } else {
                        targetPose = new Pose2d(1.0, 1.9, Rotation2d.kZero);
                    }
                }
            } else {
                // in home zone, aim at hub
                targetPose = 
                    ((AllianceUtil.isRedAlliance()) ? FieldConstants.hubRedAlliance : FieldConstants.hubBlueAlliance);
            }
        } else {
            // passing is disabled, aim at hub
            targetPose = 
                ((AllianceUtil.isRedAlliance()) ? FieldConstants.hubRedAlliance : FieldConstants.hubBlueAlliance);
        }
        
        // get result of distance map for left shooter
        Matrix<N4, N1> mapResult = distMapMeters.get(leftDist);
        
        // extract RPM and angle from vector
        double targetLeftRPM = mapResult.get(0, 0);
        double targetLeftHoodAngle = mapResult.get(1, 0);
        // get air time for left shooter
        double ballAirTimeLeft = getFlightTime(leftDist);

        // get result of distance map for right shooter
        mapResult = distMapMeters.get(rightDist);
        
        // extract RPM and angle from vector
        double targetRightRPM = mapResult.get(2, 0);
        double targetRightHoodAngle = mapResult.get(3, 0);
        // get air time for right shooter
        double ballAirTimeRight = getFlightTime(rightDist);

        // move turrets
        leftTurret.pointAtWithVelocity(targetPose, ballAirTimeLeft, acceleratedFieldVelocity);
        rightTurret.pointAtWithVelocity(targetPose, ballAirTimeRight, acceleratedFieldVelocity);

        // set RPM
        if (revUp) {
            setTargetRPMsInbuilt(targetLeftRPM, targetRightRPM);
            // setTargetRPMs(targetRightRPM, targetLeftRPM);
        }
        else {
            // use rest RPM to save power unless revUp is true
            setTargetRPMsInbuilt(REST_RPM, REST_RPM);
            // setTargetRPMs(REST_RPM, REST_RPM);
        }

        // only keep the hood raised if safe to raise the hood and the manipulator is holding revUp
        if (hoodSafe && revUp) {
            setHoodAngle(targetLeftHoodAngle, targetRightHoodAngle);
        } 
        else {
            // stow hood
            setHoodAngle(HOOD_STOW_ANGLE_DEG, HOOD_STOW_ANGLE_DEG);
        }

        leftHoodZeroed = false;
        rightHoodZeroed = false;

        // demo code
        // leftTurret.setTargetFullRotation(0);
        // rightTurret.setTargetFullRotation(0);
        // setTargetRPMsInbuilt(2250, 2250);
        // setHoodAngle(15, 15);
    }

    /**
     * helper function for SOTM, gets the estimated time that the fuel will be in the air
     * @param distanceMeters distance from the hub
     * @return the flight time
     */
    private double getFlightTime(double distanceMeters) {
        // passing, shoot on the move should be disabled
        if (distanceMeters < 0) {
            return 0;
        }

        // acceleration from gravity (FPS)
        final double G        = 32.174;
        // velocity of ball coming out of the shooter
        final double V0       = 18; // measured at 3000 rpm
        // launch height (feet)
        final double H_LAUNCH = 16.0 / 12.0;
        // target height (feet)
        final double H_TARGET = 56.5 / 12.0;

        // equation needs angle from flat, but we store angle from vertical.
        double rad = Math.toRadians(90 - distMapMeters.get(distanceMeters).get(1, 0));
        double rpm = distMapMeters.get(distanceMeters).get(0, 0);

        // adjusting the measured speed for our current rpm
        double Vy  = (rpm / 3000) * V0 * Math.sin(rad);

        double a = -0.5 * G;
        double b = Vy;
        double c = H_LAUNCH - H_TARGET;

        // b^2 - 4ac
        double discriminant = (b * b) - (4 * a * c);
        if (discriminant < 0) return 0.8;

        // (-b +/- discriminant) / 2a
        double t1 = (-b + Math.sqrt(discriminant)) / (2 * a);
        double t2 = (-b - Math.sqrt(discriminant)) / (2 * a);

        if (t1 > 0 && t2 > 0) return Math.max(t1, t2);
        if (t1 > 0) return t1;
        if (t2 > 0) return t2;
        // quadratic failed, return 0.8 seconds as a last resort
        return 0.8;
    }

    public void tuneShooter(
        boolean rightShooter, double targetRPM, double targetHoodAngleDeg, 
        double nF, double nP, double nI, double nD
    ) {
        if (rightShooter) {
            rightPIDController.setPID(nP, nI, nD);
            RIGHT_F = nF;

            setTargetRPMs(targetRPM, 0);
            setHoodAngle(0, targetHoodAngleDeg);
        } else {
            leftPIDController.setPID(nP, nI, nD);
            LEFT_F = nF;

            setTargetRPMs(0, targetRPM);
            setHoodAngle(targetHoodAngleDeg, 0);
        }
    }

    /**
     * Sets voltage of the shooter motors according to target RPMs.
     * @param targetRightRPM Target RPM of the right motor.
     * @param targetleftRPM Target RPM of the left motor.
     */
    public void setTargetRPMs(double targetRightRPM, double targetLeftRPM) {
        // get current RPM
        double currentRightRPM = rightMotorEncoder.getVelocity();
        double currentLeftRPM = leftMotorEncoder.getVelocity();

        // log current RPM
        SmartDashboard.putNumber("Left RPM", currentLeftRPM);
        SmartDashboard.putNumber("Right RPM", currentRightRPM);

        // calculate voltage via PIDF controller
        double leftVoltage = LEFT_F * targetLeftRPM + leftPIDController.calculate(currentLeftRPM, targetLeftRPM);
        double rightVoltage = RIGHT_F * targetRightRPM + rightPIDController.calculate(currentRightRPM, targetRightRPM);

        // clamp voltage to usable values
        rightVoltage = MathUtil.clamp(rightVoltage, -12, 12);
        leftVoltage = MathUtil.clamp(leftVoltage, -12, 12);

        // set voltage to motor
        rightMotor.setVoltage(rightVoltage);
        leftMotor.setVoltage(leftVoltage);
    }

    public void setTargetRPMsInbuilt(double targetLeftRPM, double targetRightRPM) {
        // get current RPM
        double currentRightRPM = rightMotorEncoder.getVelocity();
        double currentLeftRPM = leftMotorEncoder.getVelocity();

        // log current RPM
        SmartDashboard.putNumber("Left RPM", currentLeftRPM);
        SmartDashboard.putNumber("Right RPM", currentRightRPM);

        // use inbuilt motor controller PIDF to reduce latency
        leftInbuiltPIDController.setSetpoint(
            targetLeftRPM, 
            ControlType.kVelocity, 

            ClosedLoopSlot.kSlot0, 

            LEFT_F, 
            ArbFFUnits.kVoltage
        );
        
        rightInbuiltPIDController.setSetpoint(
            targetRightRPM, 
            ControlType.kVelocity, 

            ClosedLoopSlot.kSlot0, 

            RIGHT_F, 
            ArbFFUnits.kVoltage
        );
    }

    /**
     * Moves the hood according to a target angle. targetAngleDeg should be between HOOD_MIN_ANGLE_DEG and HOOD_MAX_ANGLE_DEG.
     * @param targetLeftAngleDeg The target angle, in degrees. Clamped to HOOD_MIN_ANGLE_DEG and HOOD_MAX_ANGLE_DEG.
     */
    public void setHoodAngle(double targetLeftAngleDeg, double targetRightAngleDeg) {
        // clamp the target angle to usable range
        targetLeftAngleDeg = MathUtil.clamp(targetLeftAngleDeg, HOOD_MIN_ANGLE_DEG, HOOD_MAX_ANGLE_DEG);
        targetRightAngleDeg = MathUtil.clamp(targetRightAngleDeg, HOOD_MIN_ANGLE_DEG, HOOD_MAX_ANGLE_DEG);

        // log the target angle
        SmartDashboard.putNumber("Target Left Hood", targetLeftAngleDeg);
        SmartDashboard.putNumber("Target Right Hood", targetRightAngleDeg);

        // get current hood angle
        double currLeftPositionDeg = leftHoodEncoder.getPosition();
        double currRightPositionDeg = rightHoodEncoder.getPosition();

        // calculate voltage from PID
        double leftVoltage = leftHoodPIDController.calculate(currLeftPositionDeg, targetLeftAngleDeg);
        // clamp to reasonable value
        leftVoltage = MathUtil.clamp(leftVoltage, -12, 12);
        // stop motor if PID tries to go above max angle
        leftVoltage = applySoftStop(leftVoltage, currLeftPositionDeg);

        // same as above but for right hood
        double rightVoltage = rightHoodPIDController.calculate(currRightPositionDeg, targetRightAngleDeg);
        rightVoltage = MathUtil.clamp(rightVoltage, -12, 12);
        rightVoltage = applySoftStop(rightVoltage, currRightPositionDeg);

        // set hood voltage
        leftHoodMotor.setVoltage(leftVoltage);
        rightHoodMotor.setVoltage(rightVoltage);
    }

    /**
     * helper function for hood PID controller, stops hood motor if PID tries to push past the max/min angle
     * @param voltage PID output voltage
     * @param currentAngleDeg current hood angle
     * @return the adjusted voltage
     */
    private double applySoftStop(double voltage, double currentAngleDeg) {
        // Distance from each hard limit
        double distFromMin = currentAngleDeg - HOOD_MIN_ANGLE_DEG;
        double distFromMax = HOOD_MAX_ANGLE_DEG - currentAngleDeg;

        // Hard stop: zero voltage if already past limits
        if (distFromMin <= 0 && voltage < 0) return 0;
        if (distFromMax <= 0 && voltage > 0) return 0;

        // Soft stop: scale down voltage approaching min
        if (distFromMin < HOOD_SOFT_STOP_ZONE_DEG && voltage < 0) {
            voltage *= (distFromMin / HOOD_SOFT_STOP_ZONE_DEG);
        }

        // Soft stop: scale down voltage approaching max
        if (distFromMax < HOOD_SOFT_STOP_ZONE_DEG && voltage > 0) {
            voltage *= (distFromMax / HOOD_SOFT_STOP_ZONE_DEG);
        }

        return voltage;
    }

    /**
     * stops flywheel motors
     */
    public void stopWheels() {
        rightMotor.stopMotor();
        leftMotor.stopMotor();
    }

    /**
     * stops hood motors
     */
    public void stopHood() {
        leftHoodMotor.stopMotor();
        rightHoodMotor.stopMotor();
    }

    /**
     * logging of flywheel RPM
     */
    public void printWheelRPMs() {
        SmartDashboard.putNumber("Shooter/CurrentRightRPM", rightMotorEncoder.getVelocity());
        SmartDashboard.putNumber("Shooter/CurrentLeftRPM", leftMotorEncoder.getVelocity());
    }

    /**
     * detects whether both flywheels are at the target RPM
     * @return true if both wheels have been within their tolerance for several loops, otherwise false
     */
    public boolean atTargetRPM() {
        if (leftPIDController.atSetpoint() && rightPIDController.atSetpoint()) {
            atTargetRPMCount ++;
        } else {
            atTargetRPMCount = 0;
        }

        SmartDashboard.putBoolean("atTargetRPM", atTargetRPMCount >= 5);

        return atTargetRPMCount >= 5;
    }

    public TurretStatus getTurretStatus() {
        if (leftTurret.isOnTarget() == false) {
            if (rightTurret.isOnTarget() == false) {
                return TurretStatus.BOTH_OFF_TARGET;
            }
            else {
                return TurretStatus.LEFT_OFF_TARGET;
            }
        }
        else {
            if (rightTurret.isOnTarget() == false) {
                return TurretStatus.RIGHT_OFF_TARGET;
            }
            else {
                return TurretStatus.ON_TARGET;
            }
        }
    }

    /******************************************************************************************************
     *
     * TEST PROGRAMS
     *
     ******************************************************************************************************/

    // public void testVoltageVsVelocity(double voltage) {
    //     double velocity;

    //     rightMotor.setVoltage(voltage);
    //     velocity = rightMotorEncoder.getVelocity();
    //     System.out.println("velocity = " + velocity + "    " + voltage);
    // }

    public void configureInbuiltFlywheelPID(
        boolean rightShooter,
        double nF, double nP, double nI, double nD
    ) {
        if (rightShooter) {
            RIGHT_F = nF;
            rightMotorConfig.closedLoop.pid(nP, nI, nD).feedForward.kV(nF);
            rightMotor.configure(rightMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
        } else {
            LEFT_F = nF;
            leftMotorConfig.closedLoop.pid(nP, nI, nD).feedForward.kV(nF);
            leftMotor.configure(leftMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
        }
    }

    public void testLeftTurret() {
        leftTurret.setTurretMotorVoltage(12);
        leftTurret.logMotorPosition();
        leftTurret.logMotorVelocity();
    }

    public void setTargetLeftTurretPos(double targetPosDegrees) {
        leftTurret.setTargetFullRotation(targetPosDegrees);
    }

    public void setTargetRightTurretPos(double targetPosDegrees) {
        rightTurret.setTargetFullRotation(targetPosDegrees);
    }

    public double hoodZeroingProgram() {
        if (leftHoodZeroed == false) {
            leftHoodMotor.setVoltage(HOOD_ZEROING_VOLTAGE);

            if (leftHoodMotor.getOutputCurrent() > HOOD_ZEROING_MAX_CURRENT) {
                leftHoodMotor.stopMotor();
                initLeftHood();
                initLeftHood();
                leftHoodZeroed = true;
            }
        }

        if (rightHoodZeroed == false) {
            rightHoodMotor.setVoltage(HOOD_ZEROING_VOLTAGE);

            if (rightHoodMotor.getOutputCurrent() > HOOD_ZEROING_MAX_CURRENT) {
                rightHoodMotor.stopMotor();
                initRightHood();
                initRightHood();
                rightHoodZeroed = true;
            }
        }

        if (leftHoodZeroed && rightHoodZeroed) {
            return Robot.DONE;
        }

        return Robot.CONT;
    }
}