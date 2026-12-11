// LimelightHelpers v1.14+ (2026 MegaTag2 Uyumlu Tam Sürüm)
package frc.robot;

import com.fasterxml.jackson.annotation.JsonFormat;
import com.fasterxml.jackson.annotation.JsonFormat.Shape;
import com.fasterxml.jackson.annotation.JsonProperty;
import com.fasterxml.jackson.core.JsonProcessingException;
import com.fasterxml.jackson.databind.DeserializationFeature;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleArrayEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import java.io.IOException;
import java.net.HttpURLConnection;
import java.net.URI;
import java.net.URL;
import java.util.Map;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ConcurrentHashMap;

public class LimelightHelpers {

    private static final Map<String, DoubleArrayEntry> doubleArrayEntries = new ConcurrentHashMap<>();

    public static class RawFiducial {
        public int id = 0;
        public double txnc = 0;
        public double tync = 0;
        public double ta = 0;
        public double distToCamera = 0;
        public double distToRobot = 0;
        public double ambiguity = 0;

        public RawFiducial(int id, double txnc, double tync, double ta, double distToCamera, double distToRobot, double ambiguity) {
            this.id = id;
            this.txnc = txnc;
            this.tync = tync;
            this.ta = ta;
            this.distToCamera = distToCamera;
            this.distToRobot = distToRobot;
            this.ambiguity = ambiguity;
        }
    }

    public static class PoseEstimate {
        public Pose2d pose;
        public double timestampSeconds;
        public double latency;
        public int tagCount;
        public double tagSpan;
        public double avgTagDist;
        public double avgTagArea;
        public RawFiducial[] rawFiducials;
        public boolean isMegaTag2;

        public PoseEstimate() {
            this.pose = new Pose2d();
            this.rawFiducials = new RawFiducial[0];
        }

        public PoseEstimate(Pose2d pose, double timestampSeconds, double latency,
                            int tagCount, double tagSpan, double avgTagDist,
                            double avgTagArea, RawFiducial[] rawFiducials, boolean isMegaTag2) {
            this.pose = pose;
            this.timestampSeconds = timestampSeconds;
            this.latency = latency;
            this.tagCount = tagCount;
            this.tagSpan = tagSpan;
            this.avgTagDist = avgTagDist;
            this.avgTagArea = avgTagArea;
            this.rawFiducials = rawFiducials;
            this.isMegaTag2 = isMegaTag2;
        }
    }

    public static class LimelightTarget_Retro {
        @JsonProperty("t6c_ts") private double[] cameraPose_TargetSpace = new double[6];
        @JsonProperty("t6r_fs") private double[] robotPose_FieldSpace = new double[6];
        @JsonProperty("t6r_ts") private double[] robotPose_TargetSpace = new double[6];
        @JsonProperty("t6t_cs") private double[] targetPose_CameraSpace = new double[6];
        @JsonProperty("t6t_rs") private double[] targetPose_RobotSpace = new double[6];
        @JsonProperty("ta") public double ta;
        @JsonProperty("tx") public double tx;
        @JsonProperty("txp") public double tx_pixels;
        @JsonProperty("ty") public double ty;
        @JsonProperty("typ") public double ty_pixels;
        @JsonProperty("ts") public double ts;

        public Pose3d getCameraPose_TargetSpace() { return toPose3D(cameraPose_TargetSpace); }
        public Pose3d getRobotPose_FieldSpace() { return toPose3D(robotPose_FieldSpace); }
        public Pose3d getRobotPose_TargetSpace() { return toPose3D(robotPose_TargetSpace); }
        public Pose3d getTargetPose_CameraSpace() { return toPose3D(targetPose_CameraSpace); }
        public Pose3d getTargetPose_RobotSpace() { return toPose3D(targetPose_RobotSpace); }
        public Pose2d getCameraPose_TargetSpace2D() { return toPose2D(cameraPose_TargetSpace); }
        public Pose2d getRobotPose_FieldSpace2D() { return toPose2D(robotPose_FieldSpace); }
        public Pose2d getRobotPose_TargetSpace2D() { return toPose2D(robotPose_TargetSpace); }
        public Pose2d getTargetPose_CameraSpace2D() { return toPose2D(targetPose_CameraSpace); }
        public Pose2d getTargetPose_RobotSpace2D() { return toPose2D(targetPose_RobotSpace); }
    }

    public static class LimelightTarget_Fiducial {
        @JsonProperty("fID") public double fiducialID;
        @JsonProperty("fam") public String fiducialFamily;
        @JsonProperty("t6c_ts") private double[] cameraPose_TargetSpace = new double[6];
        @JsonProperty("t6r_fs") private double[] robotPose_FieldSpace = new double[6];
        @JsonProperty("t6r_ts") private double[] robotPose_TargetSpace = new double[6];
        @JsonProperty("t6t_cs") private double[] targetPose_CameraSpace = new double[6];
        @JsonProperty("t6t_rs") private double[] targetPose_RobotSpace = new double[6];
        @JsonProperty("ta") public double ta;
        @JsonProperty("tx") public double tx;
        @JsonProperty("txp") public double tx_pixels;
        @JsonProperty("ty") public double ty;
        @JsonProperty("typ") public double ty_pixels;
        @JsonProperty("ts") public double ts;

        public Pose3d getCameraPose_TargetSpace() { return toPose3D(cameraPose_TargetSpace); }
        public Pose3d getRobotPose_FieldSpace() { return toPose3D(robotPose_FieldSpace); }
        public Pose3d getRobotPose_TargetSpace() { return toPose3D(robotPose_TargetSpace); }
        public Pose3d getTargetPose_CameraSpace() { return toPose3D(targetPose_CameraSpace); }
        public Pose3d getTargetPose_RobotSpace() { return toPose3D(targetPose_RobotSpace); }
        public Pose2d getCameraPose_TargetSpace2D() { return toPose2D(cameraPose_TargetSpace); }
        public Pose2d getRobotPose_FieldSpace2D() { return toPose2D(robotPose_FieldSpace); }
        public Pose2d getRobotPose_TargetSpace2D() { return toPose2D(robotPose_TargetSpace); }
        public Pose2d getTargetPose_CameraSpace2D() { return toPose2D(targetPose_CameraSpace); }
        public Pose2d getTargetPose_RobotSpace2D() { return toPose2D(targetPose_RobotSpace); }
    }

    public static class LimelightTarget_Barcode {}

    public static class LimelightTarget_Classifier {
        @JsonProperty("class") public String className;
        @JsonProperty("classID") public double classID;
        @JsonProperty("conf") public double confidence;
        @JsonProperty("zone") public double zone;
        @JsonProperty("tx") public double tx;
        @JsonProperty("txp") public double tx_pixels;
        @JsonProperty("ty") public double ty;
        @JsonProperty("typ") public double ty_pixels;
    }

    public static class LimelightTarget_Detector {
        @JsonProperty("class") public String className;
        @JsonProperty("classID") public double classID;
        @JsonProperty("conf") public double confidence;
        @JsonProperty("ta") public double ta;
        @JsonProperty("tx") public double tx;
        @JsonProperty("txp") public double tx_pixels;
        @JsonProperty("ty") public double ty;
        @JsonProperty("typ") public double ty_pixels;
    }

    public static class Results {
        @JsonProperty("pID") public double pipelineID;
        @JsonProperty("tl") public double latency_pipeline;
        @JsonProperty("cl") public double latency_capture;
        public double latency_jsonParse;
        @JsonProperty("ts") public double timestamp_LIMELIGHT_publish;
        @JsonProperty("ts_rio") public double timestamp_RIOFPGA_capture;
        @JsonProperty("v") @JsonFormat(shape = Shape.NUMBER) public boolean valid;
        @JsonProperty("botpose") public double[] botpose = new double[6];
        @JsonProperty("botpose_wpired") public double[] botpose_wpired = new double[6];
        @JsonProperty("botpose_wpiblue") public double[] botpose_wpiblue = new double[6];
        @JsonProperty("t6c_rs") public double[] camerapose_robotspace = new double[6];
        @JsonProperty("Retro") public LimelightTarget_Retro[] targets_Retro = new LimelightTarget_Retro[0];
        @JsonProperty("Fiducial") public LimelightTarget_Fiducial[] targets_Fiducials = new LimelightTarget_Fiducial[0];
        @JsonProperty("Classifier") public LimelightTarget_Classifier[] targets_Classifier = new LimelightTarget_Classifier[0];
        @JsonProperty("Detector") public LimelightTarget_Detector[] targets_Detector = new LimelightTarget_Detector[0];
        @JsonProperty("Barcode") public LimelightTarget_Barcode[] targets_Barcode = new LimelightTarget_Barcode[0];

        public Pose3d getBotPose3d() { return toPose3D(botpose); }
        public Pose3d getBotPose3d_wpiRed() { return toPose3D(botpose_wpired); }
        public Pose3d getBotPose3d_wpiBlue() { return toPose3D(botpose_wpiblue); }
        public Pose2d getBotPose2d() { return toPose2D(botpose); }
        public Pose2d getBotPose2d_wpiRed() { return toPose2D(botpose_wpired); }
        public Pose2d getBotPose2d_wpiBlue() { return toPose2D(botpose_wpiblue); }
    }

    public static class LimelightResults {
        @JsonProperty("Results")
        public Results targetingResults = new Results();
    }

    private static ObjectMapper mapper;
    static boolean profileJSON = false;

    static final String sanitizeName(String name) {
        if (name == null || name.isEmpty()) {
            return "limelight";
        }
        return name;
}
private static Pose3d toPose3D(double[] inData) {
if (inData == null || inData.length < 6) {
return new Pose3d();
}
return new Pose3d(
new Translation3d(inData[0], inData[1], inData[2]),
new Rotation3d(
Units.degreesToRadians(inData[3]),
Units.degreesToRadians(inData[4]),
Units.degreesToRadians(inData[5])
)
);
}
private static Pose2d toPose2D(double[] inData) {
if (inData == null || inData.length < 6) {
return new Pose2d();
}
return new Pose2d(
new Translation2d(inData[0], inData[1]),
new Rotation2d(Units.degreesToRadians(inData[5]))
);
}
public static NetworkTable getLimelightNTTable(String tableName) {
return NetworkTableInstance.getDefault().getTable(sanitizeName(tableName));
}
public static NetworkTableEntry getLimelightNTTableEntry(String tableName, String entryName) {
return getLimelightNTTable(tableName).getEntry(entryName);
}
public static DoubleArrayEntry getLimelightDoubleArrayEntry(String tableName, String entryName) {
String key = sanitizeName(tableName) + "/" + entryName;
return doubleArrayEntries.computeIfAbsent(key, k ->
getLimelightNTTable(tableName).getDoubleArrayTopic(entryName).getEntry(new double[0])
);
}
public static double getLimelightNTDouble(String tableName, String entryName) {
return getLimelightNTTableEntry(tableName, entryName).getDouble(0.0);
}
public static void setLimelightNTDouble(String tableName, String entryName, double val) {
getLimelightNTTableEntry(tableName, entryName).setDouble(val);
}
public static void setLimelightNTDoubleArray(String tableName, String entryName, double[] val) {
getLimelightNTTableEntry(tableName, entryName).setDoubleArray(val);
}
public static double[] getLimelightNTDoubleArray(String tableName, String entryName) {
return getLimelightNTTableEntry(tableName, entryName).getDoubleArray(new double[0]);
}
public static String getLimelightNTString(String tableName, String entryName) {
return getLimelightNTTableEntry(tableName, entryName).getString("");
}
public static URL getLimelightURLString(String tableName, String request) {
try {
return URI.create("http://" + sanitizeName(tableName) + ".local:5807/" + request).toURL();
} catch (Exception e) {
System.err.println("bad LL URL");
return null;
}
}
public static double getTX(String limelightName) { return getLimelightNTDouble(limelightName, "tx"); }
public static double getTY(String limelightName) { return getLimelightNTDouble(limelightName, "ty"); }
public static double getTA(String limelightName) { return getLimelightNTDouble(limelightName, "ta"); }
public static double getLatency_Pipeline(String limelightName) { return getLimelightNTDouble(limelightName, "tl"); }
public static double getLatency_Capture(String limelightName) { return getLimelightNTDouble(limelightName, "cl"); }
public static double getCurrentPipelineIndex(String limelightName) { return getLimelightNTDouble(limelightName, "getpipe"); }
public static String getJSONDump(String limelightName) { return getLimelightNTString(limelightName, "json"); }
public static boolean getTV(String limelightName) { return 1.0 == getLimelightNTDouble(limelightName, "tv"); }
public static double[] getBotPose(String limelightName) { return getLimelightNTDoubleArray(limelightName, "botpose"); }
public static double[] getBotPose_wpiRed(String limelightName) { return getLimelightNTDoubleArray(limelightName, "botpose_wpired"); }
public static double[] getBotPose_wpiBlue(String limelightName) { return getLimelightNTDoubleArray(limelightName, "botpose_wpiblue"); }
public static double[] getBotPose_TargetSpace(String limelightName) { return getLimelightNTDoubleArray(limelightName, "botpose_targetspace"); }
public static double[] getCameraPose_TargetSpace(String limelightName) { return getLimelightNTDoubleArray(limelightName, "camerapose_targetspace"); }
public static double[] getTargetPose_CameraSpace(String limelightName) { return getLimelightNTDoubleArray(limelightName, "targetpose_cameraspace"); }
public static double[] getTargetPose_RobotSpace(String limelightName) { return getLimelightNTDoubleArray(limelightName, "targetpose_robotspace"); }
public static double[] getTargetColor(String limelightName) { return getLimelightNTDoubleArray(limelightName, "tc"); }
public static double getFiducialID(String limelightName) { return getLimelightNTDouble(limelightName, "tid"); }
public static double getNeuralClassID(String limelightName) { return getLimelightNTDouble(limelightName, "tclass"); }
public static Pose3d getBotPose3d(String limelightName) { return toPose3D(getBotPose(limelightName)); }
public static Pose3d getBotPose3d_wpiRed(String limelightName) { return toPose3D(getBotPose_wpiRed(limelightName)); }
public static Pose3d getBotPose3d_wpiBlue(String limelightName) { return toPose3D(getBotPose_wpiBlue(limelightName)); }
public static Pose3d getBotPose3d_TargetSpace(String limelightName) { return toPose3D(getBotPose_TargetSpace(limelightName)); }
public static Pose3d getCameraPose3d_TargetSpace(String limelightName) { return toPose3D(getCameraPose_TargetSpace(limelightName)); }
public static Pose3d getTargetPose3d_CameraSpace(String limelightName) { return toPose3D(getTargetPose_CameraSpace(limelightName)); }
public static Pose3d getTargetPose3d_RobotSpace(String limelightName) { return toPose3D(getTargetPose_RobotSpace(limelightName)); }
public static Pose3d getCameraPose3d_RobotSpace(String limelightName) { return toPose3D(getLimelightNTDoubleArray(limelightName, "camerapose_robotspace")); }
public static Pose2d getBotPose2d_wpiBlue(String limelightName) { return toPose2D(getBotPose_wpiBlue(limelightName)); }
public static Pose2d getBotPose2d_wpiRed(String limelightName) { return toPose2D(getBotPose_wpiRed(limelightName)); }
public static Pose2d getBotPose2d(String limelightName) { return toPose2D(getBotPose(limelightName)); }
/**
* MegaTag2 için robotun jiroskop yönelimini Limelight'a iletir.
*/
public static void SetRobotOrientation(String limelightName, double yaw, double yawRate,
double pitch, double pitchRate,
double roll, double rollRate) {
double[] entries = new double[6];
entries[0] = yaw;
entries[1] = yawRate;
entries[2] = pitch;
entries[3] = pitchRate;
entries[4] = roll;
entries[5] = rollRate;
setLimelightNTDoubleArray(limelightName, "robot_orientation_set", entries);
NetworkTableInstance.getDefault().flush();
}
private static PoseEstimate getBotPoseEstimate(String limelightName, String entryName, boolean isMegaTag2) {
DoubleArrayEntry poseEntry = getLimelightDoubleArrayEntry(limelightName, entryName);
TimestampedDoubleArray tsValue = poseEntry.getAtomic();
double[] poseArray = tsValue.value;
long timestamp = tsValue.timestamp;
if (poseArray == null || poseArray.length == 0) {
return null;
}
Pose2d pose = toPose2D(poseArray);
double latency = poseArray.length > 6 ? poseArray[6] : 0.0;
int tagCount = poseArray.length > 7 ? (int) poseArray[7] : 0;
double tagSpan = poseArray.length > 8 ? poseArray[8] : 0.0;
double avgTagDist = poseArray.length > 9 ? poseArray[9] : 0.0;
double avgTagArea = poseArray.length > 10 ? poseArray[10] : 0.0;
double adjustedTimestamp = (timestamp / 1000000.0) - (latency / 1000.0);
RawFiducial[] rawFiducials = new RawFiducial[tagCount];
int valsPerFiducial = 7;
int expectedTotalVals = 11 + (valsPerFiducial * tagCount);
if (poseArray.length == expectedTotalVals) {
for (int i = 0; i < tagCount; i++) {
int baseIndex = 11 + (i * valsPerFiducial);
int id = (int) poseArray[baseIndex];
double txnc = poseArray[baseIndex + 1];
double tync = poseArray[baseIndex + 2];
double ta = poseArray[baseIndex + 3];
double distToCamera = poseArray[baseIndex + 4];
double distToRobot = poseArray[baseIndex + 5];
double ambiguity = poseArray[baseIndex + 6];
rawFiducials[i] = new RawFiducial(id, txnc, tync, ta, distToCamera, distToRobot, ambiguity);
}
}
return new PoseEstimate(pose, adjustedTimestamp, latency, tagCount, tagSpan, avgTagDist, avgTagArea, rawFiducials, isMegaTag2);
}
public static PoseEstimate getBotPoseEstimate_wpiBlue(String limelightName) {
return getBotPoseEstimate(limelightName, "botpose_wpiblue", false);
}
public static PoseEstimate getBotPoseEstimate_wpiRed(String limelightName) {
return getBotPoseEstimate(limelightName, "botpose_wpired", false);
}
public static PoseEstimate getBotPoseEstimate_wpiBlue_MegaTag2(String limelightName) {
return getBotPoseEstimate(limelightName, "botpose_orb_wpiblue", true);
}
public static PoseEstimate getBotPoseEstimate_wpiRed_MegaTag2(String limelightName) {
return getBotPoseEstimate(limelightName, "botpose_orb_wpired", true);
}
public static void setPipelineIndex(String limelightName, int pipelineIndex) {
setLimelightNTDouble(limelightName, "pipeline", pipelineIndex);
}
public static void setLEDMode_PipelineControl(String limelightName) { setLimelightNTDouble(limelightName, "ledMode", 0); }
public static void setLEDMode_ForceOff(String limelightName) { setLimelightNTDouble(limelightName, "ledMode", 1); }
public static void setLEDMode_ForceBlink(String limelightName) { setLimelightNTDouble(limelightName, "ledMode", 2); }
public static void setLEDMode_ForceOn(String limelightName) { setLimelightNTDouble(limelightName, "ledMode", 3); }
public static void setStreamMode_Standard(String limelightName) { setLimelightNTDouble(limelightName, "stream", 0); }
public static void setStreamMode_PiPMain(String limelightName) { setLimelightNTDouble(limelightName, "stream", 1); }
public static void setStreamMode_PiPSecondary(String limelightName) { setLimelightNTDouble(limelightName, "stream", 2); }
public static void setCameraMode_Processor(String limelightName) { setLimelightNTDouble(limelightName, "camMode", 0); }
public static void setCameraMode_Driver(String limelightName) { setLimelightNTDouble(limelightName, "camMode", 1); }
public static void setCropWindow(String limelightName, double cropXMin, double cropXMax, double cropYMin, double cropYMax) {
setLimelightNTDoubleArray(limelightName, "crop", new double[]{cropXMin, cropXMax, cropYMin, cropYMax});
}
public static void setCameraPose_RobotSpace(String limelightName, double forward, double side, double up, double roll, double pitch, double yaw) {
setLimelightNTDoubleArray(limelightName, "camerapose_robotspace_set", new double[]{forward, side, up, roll, pitch, yaw});
}
public static void setPythonScriptData(String limelightName, double[] outgoingPythonData) {
setLimelightNTDoubleArray(limelightName, "llrobot", outgoingPythonData);
}
public static double[] getPythonScriptData(String limelightName) {
return getLimelightNTDoubleArray(limelightName, "llpython");
}
public static CompletableFuture takeSnapshot(String tableName, String snapshotName) {
return CompletableFuture.supplyAsync(() -> SYNCH_TAKESNAPSHOT(tableName, snapshotName));
}
private static boolean SYNCH_TAKESNAPSHOT(String tableName, String snapshotName) {
URL url = getLimelightURLString(tableName, "capturesnapshot");
if (url == null) return false;
try {
HttpURLConnection connection = (HttpURLConnection) url.openConnection();
connection.setRequestMethod("GET");
if (snapshotName != null && !snapshotName.isEmpty()) {
connection.setRequestProperty("snapname", snapshotName);
}
return connection.getResponseCode() == 200;
} catch (IOException e) {
System.err.println(e.getMessage());
}
return false;
}
public static LimelightResults getLatestResults(String limelightName) {
long start = System.nanoTime();
LimelightResults results = new LimelightResults();
if (mapper == null) {
mapper = new ObjectMapper().configure(DeserializationFeature.FAIL_ON_UNKNOWN_PROPERTIES, false);
}
try {
results = mapper.readValue(getJSONDump(limelightName), LimelightResults.class);
} catch (JsonProcessingException e) {
System.err.println("lljson error: " + e.getMessage());
}
double millis = (System.nanoTime() - start) * 0.000001;
results.targetingResults.latency_jsonParse = millis;
if (profileJSON) {
System.out.printf("lljson: %.2f\r\n", millis);
}
return results;
}
}