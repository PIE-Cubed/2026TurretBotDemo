package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
// import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
// import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
// import edu.wpi.first.math.geometry.Translation2d;
// import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import java.util.ArrayList;
import java.util.List;
// import java.util.Optional;
// import java.awt.Shape;
// import java.awt.geom.*;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/** my odom is so etry */
public class Odometry {

    public static List<PhotonPipelineResult> cameraResults;
    public static PhotonPipelineResult latestResult;

    private final int MINIMUM_HERD_SIZE = 4; // Minimum amount of fuel in a herd
    private final int REQUIRED_APRILTAGS = 2; // Number of required AprilTags to update the AprilTag estimator
    private final double MAX_YAW_RATE_DEGREES = 360; // Maximum angular velocity(degrees/s) to update AprilTag estimator
    private final double AMBIGUITY_CUTOFF = 0.1;

    /***********************************************************************************************************************/
    /*                Standard deviations for each camera, with X and Y in meters and rotation in radians.                 */
    /***********************************************************************************************************************/
    /*                                                                  | X |   | Y |            | ROTATION |             */
    public static final Vector<N3> CAMERA1_STD_DEVS = VecBuilder.fill(0.8, 0.8, Units.degreesToRadians(7.5));
    public static final Vector<N3> CAMERA2_STD_DEVS = VecBuilder.fill(0.8, 0.8, Units.degreesToRadians(7.5));
    public static final Vector<N3> CAMERA3_STD_DEVS = VecBuilder.fill(0.8, 0.8, Units.degreesToRadians(7.5));
    public static final Vector<N3> CAMERA4_STD_DEVS = VecBuilder.fill(0.8, 0.8, Units.degreesToRadians(7.5));

    // Distances from bottom center of robot to each camera
    // When rotation is 0 for all axes the Z axis is parallel to the front of the robot.
    private final Transform3d ROBOT_TO_CAMERA1 = new Transform3d(
        Units.inchesToMeters(-11.600498),
        Units.inchesToMeters(-4.163685),
        Units.inchesToMeters(9.731509 + 1.75),
        new Rotation3d(Units.degreesToRadians(0), Units.degreesToRadians(-12.5), Units.degreesToRadians(-150))
    );

    private final Transform3d ROBOT_TO_CAMERA2 = new Transform3d(
        Units.inchesToMeters(-11.600498),
        Units.inchesToMeters(4.163685),
        Units.inchesToMeters(9.731509 + 1.75),
        new Rotation3d(Units.degreesToRadians(0), Units.degreesToRadians(-12.5), Units.degreesToRadians(150))
    );

    private final Transform3d ROBOT_TO_CAMERA3 = new Transform3d(
        Units.inchesToMeters(-7.5),
        Units.inchesToMeters(-12.5), 
        Units.inchesToMeters(12.25), 
        new Rotation3d(Units.degreesToRadians(0), Units.degreesToRadians(-18), Units.degreesToRadians(-63.849193))
    );

    private final Transform3d ROBOT_TO_CAMERA4 = new Transform3d(
        Units.inchesToMeters(-7.5),
        Units.inchesToMeters(12.5),
        Units.inchesToMeters(12.25), 
        new Rotation3d(Units.degreesToRadians(0), Units.degreesToRadians(-18), Units.degreesToRadians(63.849193))
    );

    // Photon Vision cameras
    private static PhotonCamera camera1;
    private List<PhotonPipelineResult> camera1Results;
    private static PhotonCamera camera2;
    private List<PhotonPipelineResult> camera2Results;
    private static PhotonCamera camera3;
    private List<PhotonPipelineResult> camera3Results;
    private static PhotonCamera camera4;
    private List<PhotonPipelineResult> camera4Results;

    private CameraPackage camera1Package;
    private CameraPackage camera2Package;
    private CameraPackage camera3Package;
    private CameraPackage camera4Package;

    private EstimatedRobotPose camera1RobotPose;
    private EstimatedRobotPose camera2RobotPose;
    private EstimatedRobotPose camera3RobotPose;
    private EstimatedRobotPose camera4RobotPose;

    public Drive drive;

    public Odometry(Drive drive) {
        this.drive = drive;

        // Instantiate the PhotonCameras
        camera1 = new PhotonCamera("BRCamera");
        camera2 = new PhotonCamera("BLCamera");
        camera3 = new PhotonCamera("FRCamera");
        camera4 = new PhotonCamera("FLCamera");

        // Instantiate CameraPackages
        // CameraPackage creates a PhotonPoseEstimator in the backend instead of here in order to make code more readable.
        camera1Package = new CameraPackage(camera1, ROBOT_TO_CAMERA1, AMBIGUITY_CUTOFF, MAX_YAW_RATE_DEGREES);
        camera2Package = new CameraPackage(camera2, ROBOT_TO_CAMERA2, AMBIGUITY_CUTOFF, MAX_YAW_RATE_DEGREES);
        camera3Package = new CameraPackage(camera3, ROBOT_TO_CAMERA3, AMBIGUITY_CUTOFF, MAX_YAW_RATE_DEGREES);
        camera4Package = new CameraPackage(camera4, ROBOT_TO_CAMERA4, AMBIGUITY_CUTOFF, MAX_YAW_RATE_DEGREES);
    }

    /**
     * <p> Updates the pose estimators. Calling this outside of robotPeriodic is unnecesary.
     * <p> Call once per loop.
     */
    public void updateVisionEstimators() {
        int tagCount = 0;

        tagCount += camera1Package.updateCamera(drive.getYawRateDegrees());
        tagCount += camera2Package.updateCamera(drive.getYawRateDegrees());
        tagCount += camera3Package.updateCamera(drive.getYawRateDegrees());
        tagCount += camera4Package.updateCamera(drive.getYawRateDegrees());

        if (tagCount < REQUIRED_APRILTAGS) {
            camera1RobotPose = null;
            camera2RobotPose = null;
            camera3RobotPose = null;
            camera4RobotPose = null;
        }
        else {
            camera1RobotPose = camera1Package.getPose();
            camera2RobotPose = camera2Package.getPose();
            camera3RobotPose = camera3Package.getPose();
            camera4RobotPose = camera4Package.getPose();
        }
    }

    /**
     * </p> Gets the current AprilTag-assisted field position from camera1.
     *      If no tags are seen or the Orange PIs haven't produced a new result, returns null.
     * </p> Refer to the WPILib docs for specifics on field-based odometry.
     *
     * @return The estimated Pose. (in meters)
     */
    public EstimatedRobotPose getCamera1Pose() {
        return camera1RobotPose;
    }

    /**
     * </p> Gets the current AprilTag-assisted field position from camera2.
     *      If no tags are seen or the Orange PIs haven't produced a new result, returns null.
     * </p> Refer to the WPILib docs for specifics on field-based odometry.
     *
     * @return The estimated Pose. (in meters)
     */
    public EstimatedRobotPose getCamera2Pose() {
        return camera2RobotPose;
    }

    /**
     * </p> Gets the current AprilTag-assisted field position from camera3.
     *      If no tags are seen or the Orange PIs haven't produced a new result, returns null.
     * </p> Refer to the WPILib docs for specifics on field-based odometry.
     *
     * @return The estimated Pose. (in meters)
     */
    public EstimatedRobotPose getCamera3Pose() {
        return camera3RobotPose;
    }

    /**
     * </p> Gets the current AprilTag-assisted field position from camera4.
     *      If no tags are seen or the Orange PIs haven't produced a new result, returns null.
     * </p> Refer to the WPILib docs for specifics on field-based odometry.
     *
     * @return The estimated Pose. (in meters)
     */
    public EstimatedRobotPose getCamera4Pose() {
        return camera4RobotPose;
    }

    /**
     * Gets every tag seen by each camera. May contain duplicates of the same tag.
     * @return A list of each tag seen by each camera.
     */
    public List<PhotonTrackedTarget> getAllTags() {
        ArrayList<PhotonTrackedTarget> allTags = new ArrayList<PhotonTrackedTarget>();

        allTags.addAll(camera1Results.get(camera1Results.size() - 1).getTargets());
        allTags.addAll(camera2Results.get(camera2Results.size() - 1).getTargets());
        allTags.addAll(camera3Results.get(camera3Results.size() - 1).getTargets());
        allTags.addAll(camera4Results.get(camera4Results.size() - 1).getTargets());

        return (List<PhotonTrackedTarget>) allTags;
    }

    /**
     * @return
     * The fiducial ID of the primary april tag.
     */
    public int primaryTagID() {
        return latestResult.getBestTarget().getFiducialId();
    }

    /**
     * @return
     * How many april tags the camera sees.
     */
    public int targetCount() {
        return latestResult.getTargets().size();
    }

    /**
     * @return
     * Whether the camera sees any targets.
     */
    public boolean hasTargets() {
        return !getAllTags().isEmpty();
    }

    /*************************/
    /* DEPRECATED CODE BELOW */
    /*************************/

    /**
     * @return
     * <p> Distance from the camera to the nearest/best target.
     * <p> X = forward, Y = left, Z = up. Distance is measured in meters.
     * <p> Rotation (when measured in degrees) stretches from -180 to 180, when the tag is parallel to the camera the angle is 0.
     * <p> This code is <b> deprecated. </b> This uses old code and will return null.
     */
    @Deprecated
    public Transform3d getAprilTagDistanceToCameraMetric() {
        if (latestResult == null) {
            return null;
        }

        if (!latestResult.hasTargets()) {
            return null;
        }

        Transform3d nonRotated = latestResult.getBestTarget().getBestCameraToTarget().inverse();

        return new Transform3d(
            nonRotated.getTranslation(),
            nonRotated.getRotation().rotateBy(new Rotation3d(0, 0, Units.degreesToRadians(180)))
        );
    }

    /**
     * @return
     * <p> Distance from the camera to the nearest/best target.
     * <p> X = forward, Y = left, Z = up. Distance is measured in inches.
     * <p> Rotation (when measured in degrees) stretches from -180 to 180, when the tag is parallel to the camera the angle is 0.
     * <p> This code is <b> deprecated. </b> This uses old code and will return null.
     */
    @Deprecated
    public Transform3d getAprilTagDistanceToCamera() {
        Transform3d metricTransform = getAprilTagDistanceToCameraMetric();

        if (metricTransform == null) {
            return null;
        }

        return new Transform3d(
            (Units.metersToInches(metricTransform.getX())),
            (Units.metersToInches(metricTransform.getY())),
            (Units.metersToInches(metricTransform.getZ())),
            metricTransform.getRotation()
        );
    }

    /**
     * @return
     * <p> Distance from the robot to the nearest/best target (camera POV).
     * X = forward, Y = left, Z = up. Distance is measured in meters.
     * <p> Rotation (when measured from degrees) stretches from -180 to 180, when the tag is parallel to the camera the angle is 0.
     * <p> This code is <b> deprecated. </b> This uses old code and will return null.
     */
    @Deprecated
    public Transform3d getAprilTagDistanceMetric() {
        if (getAprilTagDistanceToCameraMetric() == null) {
            return null;
        }

        return getAprilTagDistanceToCameraMetric().plus(ROBOT_TO_CAMERA1.inverse());
    }

    /**
     * @return
     * <p> Distance from the robot to the nearest/best target (camera POV).
     * X = forward, Y = left, Z = up. Distance is measured in inches.
     * <p> Rotation (when measured from degrees) stretches from -180 to 180, when the tag is parallel to the camera the angle is 0.
     * <p> This code is <b> deprecated. </b> This uses old code and will return null.
     */
    @Deprecated
    public Transform3d getAprilTagDistance() {
        if (getAprilTagDistanceToCamera() == null) {
            return null;
        }

        return getAprilTagDistanceToCamera().plus(ROBOT_TO_CAMERA1.inverse());
    }

    /**
     * @return
     * The rotation of the robot relative to the tag (0 is parallel to the tag & positive is clockwise)
     * <p> This code is <b> deprecated. </b> This uses old code and will return null.
     */
    @Deprecated
    public Rotation2d getRobotToTagRotation() {
        if (getAprilTagDistanceMetric() == null) {
            return null;
        }

        return getAprilTagDistanceMetric().getRotation().toRotation2d();
    }

    /**
     * This should be tested at some point (if used)
     * @return
     * The rotation of the robot relative to the tag (0 is pointing at the tag & positive is clockwise)
     * <p> This code is <b> deprecated. </b> This uses old code and will return null.
     */
    @Deprecated
    public Rotation2d getRrobotPointingToTagRotation() {
        if (getAprilTagDistance() == null) {
            return null;
        }

        // photonVision doesn't give this as a function (unlike the limelight) and we need
        // to calculate it manually via trigonometry
        double theta = Math.atan2(getAprilTagDistance().getY(), getAprilTagDistance().getX());

        return new Rotation2d(theta);
    }

    /*************************/
    /* CAMERA HANDLERS BELOW */
    /*************************/

    /**
     * A class containing the camera and pose estimator that handles the many nested if statements required to update pose.
     */
    public static class CameraPackage {
        private PhotonCamera camera;
        private PhotonPoseEstimator poseEstimator;

        private double ambiguityCutoff;
        private double maxYawRateDegrees;

        private EstimatedRobotPose currentPose;
        private List<PhotonPipelineResult> cameraResults;

        /**
         * Instantiator.
         * @param camera 
         * The PhotonCamera that should be used to update the pose estimator.
         * @param cameraOffset 
         * The camera offset from the center of the robot.
         * @param ambiguityCutoff 
         * The ambiguity cutoff for an AprilTag to be considered for pose, with a range from 0 to 1.
         * A cutoff of 0.1 will disregard any tags that have an ambiguity higher than 0.1.
         * (Higher ambiguity = worse pose accuracy)
         * @param maxYawRateDegrees 
         * The max yaw rate that the robot can acheive before we assume motion blur is affecting tag readings.
         */
        public CameraPackage(
            PhotonCamera camera, 
            Transform3d cameraOffset,
            double ambiguityCutoff, 
            double maxYawRateDegrees
        ) {
            this.camera = camera;
            this.poseEstimator = new PhotonPoseEstimator(
                AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark), 
                cameraOffset
            );
            this.ambiguityCutoff = ambiguityCutoff;
            this.maxYawRateDegrees = maxYawRateDegrees;
        }

        public int updateCamera(double currentYawRateDegrees) {
            cameraResults = camera.getAllUnreadResults();

            int tagCount = 0;

            if (Math.abs(currentYawRateDegrees) > maxYawRateDegrees) {
                currentPose = null;
            }

            if (cameraResults != null) { // If the camera hasn't connected yet this can be null
                if (!cameraResults.isEmpty()) { // Has the camera processed any new results?
                    PhotonPipelineResult newResult = cameraResults.get(cameraResults.size() - 1); // Getting newest result

                    if (newResult.hasTargets()) { // Does the camera see any targets?
                        tagCount += newResult.targets.size();

                        boolean allTargetsGood = true;

                        for (PhotonTrackedTarget target:newResult.targets) {
                            if (target.poseAmbiguity > ambiguityCutoff) {
                                allTargetsGood = false;
                                break;
                            }
                        }

                        // Get the estimated field pose from this camera
                        if (newResult.targets.size() >= 2 && allTargetsGood) {
                            currentPose = poseEstimator.estimateCoprocMultiTagPose(newResult).orElse(null);
                        } else {
                            if (newResult.getBestTarget().poseAmbiguity < ambiguityCutoff) {
                                currentPose = poseEstimator.estimateLowestAmbiguityPose(newResult).orElse(null);
                            }
                        }
                    } else {
                        currentPose = null;
                    }
                } else {
                    currentPose = null;
                }
            }

            return tagCount;
        }

        public EstimatedRobotPose getPose() {
            return currentPose;
        }

        public List<PhotonPipelineResult> getRawResults() {
            return cameraResults;
        }
    }

    // public static class ObjectDetector{
    //     private PhotonCamera camera;
    //     private Transform3d cameraOffset;
    //     private int minimumHerdFuel;
    //     private double maxHerdPieceDistance;

    //     private ArrayList<Pose2d> objectPositions;

    //     public ObjectDetector(
    //         PhotonCamera camera,
    //         Transform3d cameraOffset,
    //         int minimumHerdFuel,
    //         double maxHerdPieceDistance
    //     ) {
    //         this.camera = camera;
    //         this.cameraOffset = cameraOffset;
    //         this.minimumHerdFuel = minimumHerdFuel;
    //         this.maxHerdPieceDistance = maxHerdPieceDistance;

    //         objectPositions = new ArrayList<>();
    //     }

    //     public ArrayList<Pose2d> getObjectPositions() {
    //         return new ArrayList<>(objectPositions);
    //     }

    //     /**
    //      * Groups objects that are closer than the max herd piece distance into herds,
    //      * represented by a Pose2d[] containing two target poses for OTF drive ordered closest first.
    //      * @return
    //      */
    //     public ArrayList<Pose2d[]> getAllHerds() {
    //         ArrayList<ArrayList<Pose2d>> herdList = new ArrayList<>();

    //         // check if there are enough objects in FOV to constitute a herd at all
    //         if (objectPositions.size() >= minimumHerdFuel) {
    //             // clone the list of object positions so i can remove fuel i've already looked at
    //             ArrayList<Pose2d> clonedPositions = new ArrayList<>(objectPositions);

    //             // group fuel together into herds
    //             while (0 < clonedPositions.size()) {
    //                 ArrayList<Pose2d> currHerd = new ArrayList<>();

    //                 // runs groupHerds until it returns false (nothing left to group)
    //                 while (groupHerd(clonedPositions, currHerd));

    //                 herdList.add(currHerd);
    //             }
    //         }
    //         else {
    //             // not enough fuel in FOV to even try, return null and let Drive.java handle it
    //             return new ArrayList<>();
    //         }

    //         // remove any herds that don't have enough fuel
    //         for (ArrayList<Pose2d> i : herdList) {
    //             if (i.size() < minimumHerdFuel) {
    //                 herdList.remove(i);
    //             }
    //         }

    //         herdList.removeIf();

    //         Translation2d currTranslation = Drive.getPose().getTranslation();

    //         // sort list of herds based on how far they are from the robot
    //         herdList.sort(
    //             (p1, p2) -> Double.compare(
    //                 getHerdBoundBoxCenters(p1)[0].getTranslation().getDistance(currTranslation), 
    //                 getHerdBoundBoxCenters(p2)[0].getTranslation().getDistance(currTranslation)
    //             )
    //         );

    //         ArrayList<Pose2d[]> allHerdCenters = new ArrayList<>();

    //         for (ArrayList<Pose2d> i : herdList) {
    //             allHerdCenters.add(getHerdBoundBoxCenters(i));
    //         }

    //         return allHerdCenters;
    //     }

    //     /**
    //      * @return true if anything was grouped, otherwise false
    //      */
    //     private List<List<Pose2d>> groupHerd() {
    //         List<List<Pose2d>> herds = new ArrayList<>();
    //         List<Pose2d> remaining = new ArrayList<>(objectPositions);

    //         while (!remaining.isEmpty()) {
    //             List<Pose2d> herd = new ArrayList<>();
    //             herd.add(remaining.remove(remaining.size() - 1));

    //             // herd grows while we iterate by index, so new members get expanded too
    //             for (int i = 0; i < herd.size(); i++) {
    //                 Translation2d a = herd.get(i).getTranslation();
    //                 for (int j = remaining.size() - 1; j >= 0; j--) {
    //                     if (a.getDistance(remaining.get(j).getTranslation()) <= maxHerdPieceDistance) {
    //                         herd.add(remaining.remove(j));
    //                     }
    //                 }
    //             }
    //             if (herd.size() >= minimumHerdFuel) herds.add(herd);
    //         }
    //         return herds;
    //     }

    //     /**
    //      * Gets the centers of the shorter sides of the herd (calculated as a rectangle)
    //      * @param herd The herd to return the centers of
    //      * @return 
    //      * The centers in the order of [close, far]
    //      */
    //     private Pose2d[] getHerdBoundBoxCenters(ArrayList<Pose2d> herd) {
    //         Path2D herdShape = new Path2D.Double();

    //         for (int i = 0; i < herd.size(); i++) {
    //             herdShape.append((Shape) new Point2D.Double(herd.get(i).getX(), herd.get(i).getY()), (i != 0));
    //         }

    //         ArrayList<Rotation2d> lineAngles = new ArrayList<>();

    //         Translation2d prevObj = null;

    //         for (Pose2d objPose : herd) {
    //             Translation2d currObj = objPose.getTranslation();

    //             if (prevObj != null) {
    //                 lineAngles.add(currObj.minus(prevObj).getAngle());
    //             }
    //             else {
    //                 prevObj = currObj;
    //             }
    //         }

    //         Area smallestBound = new Area();
    //         double smallestBoundArea = Double.MAX_VALUE;

    //         for (Rotation2d currLineAngle : lineAngles) {
    //             Shape rotatedHerd = herdShape.createTransformedShape(AffineTransform.getRotateInstance(currLineAngle.getRadians()));

    //             Rectangle2D currentBound = rotatedHerd.getBounds2D();
    //             double currentBoundArea = currentBound.getWidth() * currentBound.getHeight();
                
    //             if (currentBoundArea < smallestBoundArea) {
    //                 smallestBound = new Area(currentBound).createTransformedArea(
    //                     AffineTransform.getRotateInstance(currLineAngle.getRadians() * -1)
    //                 );
    //                 smallestBoundArea = currentBoundArea;
    //             }
    //         }

    //         PathIterator boundIterator = smallestBound.getPathIterator(null);

    //         ArrayList<Translation2d> corners = new ArrayList<>();

    //         while (!boundIterator.isDone()) {
    //             double[] currCorner = new double[] {};
    //             boundIterator.currentSegment(currCorner);
    //             corners.add(new Translation2d(currCorner[0], currCorner[1]));
    //         }

    //         ArrayList<Translation2d> lineMiddles = new ArrayList<>();

    //         for (int i = 0; i >= 4; i++) {
    //             Translation2d currCorner = corners.get(i);
    //             // if i+1 is 4 then next corner should be index 0
    //             Translation2d nextCorner = corners.get(((i + 1) >+ 4) ? 0 : (i + 1));

    //             lineMiddles.add(currCorner.interpolate(nextCorner, 0.5));
    //         }

    //         double line1Length = corners.get(0).getDistance(lineMiddles.get(0));
    //         double line2Length = corners.get(0).getDistance(lineMiddles.get(0));

    //         if (line1Length <= line2Length) {
    //             lineMiddles.remove(3); // lines 3 and 1 are the longer sides
    //             lineMiddles.remove(1);
    //         }
    //         else {
    //             lineMiddles.remove(2); // lines 2 and 0 are the longer sides
    //             lineMiddles.remove(0);
    //         }

    //         double center1Dist = lineMiddles.get(0).getDistance(Drive.getPose().getTranslation());
    //         double center2Dist = lineMiddles.get(1).getDistance(Drive.getPose().getTranslation());

    //         if (center1Dist <= center2Dist) {
    //             Rotation2d thruAngle = lineMiddles.get(1).minus(lineMiddles.get(0)).getAngle();

    //             return new Pose2d[] {
    //                 new Pose2d(lineMiddles.get(0), thruAngle),
    //                 new Pose2d(lineMiddles.get(1), thruAngle)
    //             };
    //         }
    //         else {
    //             Rotation2d thruAngle = lineMiddles.get(0).minus(lineMiddles.get(1)).getAngle();

    //             return new Pose2d[] {
    //                 new Pose2d(lineMiddles.get(1), thruAngle),
    //                 new Pose2d(lineMiddles.get(0), thruAngle)
    //             };
    //         }
    //     }

    //     public Optional<Pose2d> getClosestObject() {
    //         return Optional.ofNullable(objectPositions.get(0));
    //     }

    //     /**
    //      * Call once per loop
    //      */
    //     public void update() {
    //         objectPositions.clear();

    //         List<PhotonPipelineResult> results = camera.getAllUnreadResults();
            
    //         if (results != null) {
    //             PhotonPipelineResult latestResult = results.get(results.size() - 1);

    //             for (PhotonTrackedTarget target : latestResult.getTargets()) {
    //                 Pose2d location = getFieldLocationOfObject(target);

    //                 if (location != null) {
    //                     objectPositions.add(location);
    //                 }
    //             }

    //             Translation2d currTranslation = Drive.getPose().getTranslation();

    //             // sort the list of object positions based on their distance to the robot
    //             objectPositions.sort(
    //                 (p1, p2) -> Double.compare(
    //                     p1.getTranslation().getDistance(currTranslation), p2.getTranslation().getDistance(currTranslation)));
    //         }
    //     }

    //     private Pose2d getFieldLocationOfObject(PhotonTrackedTarget target) {
    //         double ballRadiusMeters = Units.inchesToMeters(3);

    //         // pitch needs to be inverted to align photonvision with WPILib
    //         Rotation3d cameraToObjectAngle = new Rotation3d(
    //             0,
    //             -Units.degreesToRadians(target.getPitch()),
    //             Units.degreesToRadians(target.getYaw()));

    //         // unit ray pointing from the camera toward the ball
    //         Translation3d rayInCameraFrame = new Translation3d(1, 0, 0).rotateBy(cameraToObjectAngle);
    //         Translation3d rayInRobotFrame = rayInCameraFrame.rotateBy(cameraOffset.getRotation());

    //         // ray points up or level, so it never reaches the ball's height
    //         if (rayInRobotFrame.getZ() >= 0) {
    //             return null;
    //         }

    //         // how far along the ray to travel to reach the ball's center height
    //         double rayLengthToObject = (ballRadiusMeters - cameraOffset.getZ()) / rayInRobotFrame.getZ();

    //         Translation2d cameraOffsetTranslation2D = cameraOffset.getTranslation().toTranslation2d();
    //         Translation2d cameraToObject = new Translation2d(
    //             rayInRobotFrame.getX() * rayLengthToObject,
    //             rayInRobotFrame.getY() * rayLengthToObject);
    //         Translation2d robotToBall = cameraOffsetTranslation2D.plus(cameraToObject);

    //         // rotate/translate from robot frame into field frame
    //         Translation2d objectFieldPosition = Drive.getPose()
    //             .transformBy(new Transform2d(robotToBall, Rotation2d.kZero))
    //             .getTranslation();

    //         return new Pose2d(objectFieldPosition, Rotation2d.kZero);
    //     }
    // }
}
