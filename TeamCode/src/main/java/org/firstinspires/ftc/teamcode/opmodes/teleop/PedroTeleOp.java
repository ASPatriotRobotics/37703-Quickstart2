package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.LaunchRoutePlanner;
import org.firstinspires.ftc.teamcode.Mechanisms;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/*
 * ============================================================================================
 *  PEDRO TELEOP — drive manually, then one button to auto-drive to a launch spot and HOLD it.
 * ============================================================================================
 *
 *  DRIVER 1 (gamepad 1) — moves the robot
 *    Left stick ........ drive (field-centric)       Right stick X ... turn
 *    Right bumper ...... slow mode (hold)
 *    D-pad UP .......... auto-drive to the LEFT launch spot, then hold it
 *    D-pad DOWN ........ auto-drive to the RIGHT launch spot, then hold it
 *    (LEFT / RIGHT = as seen from our driver wall. In the code, TOP_LAUNCH = LEFT spot,
 *     BOTTOM_LAUNCH = RIGHT spot: the visualizer's top/bottom.)
 *    Any stick ......... cancel auto-drive / hold, back to manual
 *    Left bumper ....... (manual only) turn toward OUR hive cell's AprilTags (Limelight)
 *
 *  DURING INIT: pick the alliance with D-pad LEFT (red) or RIGHT (blue). Only AprilTag aiming uses it.
 *    BACK .............. pose reset: robot must be pressed into its AUTON START spot
 *
 *  SCORING — works from EITHER gamepad, so one driver can still run everything
 *    A ................. launcher on/off at POLLEN speed
 *    B ................. launcher on/off at NECTAR speed
 *    Right / left trigger  intake in / out
 *    X (hold) .......... fire: ONLY when the launcher is at speed, and (in auto mode) only
 *                        while the robot is in position. Defense can delay shots, not spoil them.
 *
 *  HOW THE "HEELS IN" WORKS: when a Pedro path ends, the follower switches to HOLD mode and keeps
 *  correcting x, y and heading from the odometry pods (which measure real motion even when the
 *  robot is shoved). This OpMode stays in auto mode until a driver touches a stick, so the hold
 *  is never dropped by accident.
 *
 *  Same coordinates for both alliances (field rotated 180 degrees this year).
 * ============================================================================================
 */
@TeleOp(name = "Pedro TeleOp", group = "Pedro")
public class PedroTeleOp extends OpMode {

    // ---------------- LAUNCH SPOTS (same as MainAuton; tune on the real field) ----------------
    private static final PoseFactory PF = PoseFactory.degrees();
    // LEFT spot (visualizer top): front faces the LEFT wall, rear (launcher) at the hive.
    public static Pose TOP_LAUNCH = PF.of(62, 132, 90);
    // RIGHT spot (visualizer bottom): front faces the RIGHT wall, rear at the hive. Off the wall so it can turn.
    public static Pose BOTTOM_LAUNCH = PF.of(56, 14, -90);
    // Where the robot is when it's pressed into the auton start spot (for the BACK pose reset).
    public static Pose RESET_POSE = PF.of(55.78, 7.66, -90);

    // ---------------- "IN POSITION" TOLERANCES ----------------
    public static double IN_POSITION_INCHES = 1.5;
    public static double IN_POSITION_DEGREES = 3.0;

    // ---------------- APRILTAG CLUSTERS (from the official cluster stickers) ----------------
    // Each HIVE CELL has 4 tags on its underside, named for the side of the field it is on.
    // Visualizer: TOP = scoring-table side = drivers' LEFT; BOTTOM = audience side = drivers' RIGHT.
    // In our shared coordinates (field rotated 180), the cell we shoot from each spot depends
    // on the alliance:
    //                          RIGHT spot (starts up)            LEFT spot
    //   RED  alliance:         RED AUDIENCE  34-37               RED SCORING   30-33
    //   BLUE alliance:         BLUE SCORING  42-45               BLUE AUDIENCE 38-41
    private static final int[] RED_SCORING   = {30, 31, 32, 33};
    private static final int[] RED_AUDIENCE  = {34, 35, 36, 37};
    private static final int[] BLUE_AUDIENCE = {38, 39, 40, 41};
    private static final int[] BLUE_SCORING  = {42, 43, 44, 45};

    // ---------------- DRIVING ----------------
    public static double STICK_DEADBAND = 0.08;
    public static double SLOW_MODE_SCALE = 0.45;
    public static double kP_AIM = 0.032;  // Limelight turn gain (manual mode, left bumper)

    // ---------------- STATE ----------------
    private Follower follower;
    private Mechanisms mech;
    private Limelight3A limelight;  // null if not configured
    private List<LynxModule> allHubs;

    private boolean autoMode = false;     // true while auto-driving to, or holding, a launch spot
    private Pose autoTarget = null;
    private String autoTargetName = "";
    private String routeMessage = "";
    private double launcherTarget = 0;
    private boolean wasReadyToFire = false;

    private boolean redAlliance = true;   // picked during INIT
    private String tagsSeen = "";
    private String cellInView = "";

    @Override
    public void init() {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(PoseStorage.currentPose);  // handed over from auton

        mech = new Mechanisms(hardwareMap);

        limelight = hardwareMap.tryGet(Limelight3A.class, "os");
        if (limelight != null) {
            limelight.pipelineSwitch(0);
            limelight.start();
        }
    }

    @Override
    public void init_loop() {
        // Alliance pick (either gamepad): D-pad LEFT = RED, D-pad RIGHT = BLUE.
        // (Not B/X: Start+B assigns gamepad 2 and would silently pick red.)
        // Only the AprilTag aiming uses the alliance.
        if (gamepad1.dpad_left || gamepad2.dpad_left) redAlliance = false;
        if (gamepad1.dpad_right || gamepad2.dpad_right) redAlliance = true;

        Pose p = PoseStorage.currentPose;
        telemetry.addLine("=== PEDRO TELEOP ===");
        telemetry.addData(">>> ALLIANCE", "%s   (D-pad left = red, right = blue)", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Starting pose", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Pose hand-off", PoseStorage.describe());

        if(gamepad1.y) {
            follower.setPose(RESET_POSE);
            PoseStorage.currentPose = RESET_POSE;
        }
        telemetry.addLine("Not coming from auton?  Press the robot into its auton");
        telemetry.addLine("start spot and press Y.  (In play, HOLD Y for 1 s.)");

//        telemetry.addLine("If auton did NOT just run, this pose is probably wrong:");
//        telemetry.addLine("press the robot into its auton start spot and hit BACK after start.");
        telemetry.addData("Limelight", limelight != null ? "found" : "NOT configured (aim disabled)");
    }

    @Override
    public void start() {
        follower.manual(0, 0, 0);
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        follower.update();

        handlePoseReset();
        updateVision();
        handleDriving();
        handleLauncher();
        handleIntakeAndFiring();

        PoseStorage.save( follower.pose(), "PedroTeleOp");
        showTelemetry();
    }

    // ============================================================================================
    //  DRIVING
    // ============================================================================================
    private void handleDriving() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        boolean sticksMoved = Math.abs(forward) > STICK_DEADBAND
                || Math.abs(strafe) > STICK_DEADBAND
                || Math.abs(turn) > STICK_DEADBAND;

        // One-button auto-drive.
        if (gamepad1.dpadUpWasPressed()) {
            startAutoDrive(TOP_LAUNCH, "LEFT");
        } else if (gamepad1.dpadDownWasPressed()) {
            startAutoDrive(BOTTOM_LAUNCH, "RIGHT");
        }

        // Touching a stick always takes control back.
        if (autoMode && sticksMoved) {
            autoMode = false;
            routeMessage = "";
        }

        if (autoMode) {
            // Path finished: Pedro normally switches to HOLD by itself. This is a backstop.
            if (follower.idle()) {
                follower.hold(autoTarget);
            }
            return;  // let Pedro drive
        }

        // ---------- manual driving ----------
        if (gamepad1.right_bumper) {
            forward *= SLOW_MODE_SCALE;
            strafe *= SLOW_MODE_SCALE;
            turn *= SLOW_MODE_SCALE;
        }

        // Limelight assist: while holding left bumper, turn toward the center of OUR hive's cell
        // (the average of whichever of its 4 tags are visible). Ignores the other alliance's hive.
        if (gamepad1.left_bumper && aimTx != null) {
            turn = -aimTx * kP_AIM;
        }

        follower.manual(ManualDrive.fieldCentric(
                new DrivePowers(forward, strafe, turn),
                follower.pose().heading(),
                0.0
        ));
    }

    // ============================================================================================
    //  VISION (Limelight, individual tags grouped by cell)
    // ============================================================================================
    private Double aimTx = null;  // average tx of our best-visible cell, or null

    private void updateVision() {
        aimTx = null;
        tagsSeen = "";
        cellInView = "";
        if (limelight == null) return;

        LLResult res = limelight.getLatestResult();
        if (res == null || !res.isValid()) return;

        int[] bottomCell = redAlliance ? RED_AUDIENCE : BLUE_SCORING;
        int[] topCell = redAlliance ? RED_SCORING : BLUE_AUDIENCE;
        double bottomSum = 0, topSum = 0;
        int bottomCount = 0, topCount = 0;
        StringBuilder seen = new StringBuilder();

        for (LLResultTypes.FiducialResult f : res.getFiducialResults()) {
            int id = f.getFiducialId();
            seen.append(id).append(' ');
            if (contains(bottomCell, id)) {
                bottomSum += f.getTargetXDegrees();
                bottomCount++;
            } else if (contains(topCell, id)) {
                topSum += f.getTargetXDegrees();
                topCount++;
            }
        }
        tagsSeen = seen.toString().trim();

        // Aim at whichever of OUR cells shows more tags. (From below, an upright cell shows its
        // tags; an upside-down cell's tags face away. This is a good hint, not a guarantee.)
        if (bottomCount > 0 && bottomCount >= topCount) {
            aimTx = bottomSum / bottomCount;
            cellInView = "RIGHT-spot cell (" + bottomCount + "/4 tags)";
        } else if (topCount > 0) {
            aimTx = topSum / topCount;
            cellInView = "LEFT-spot cell (" + topCount + "/4 tags)";
        }
    }

    private static boolean contains(int[] ids, int id) {
        for (int x : ids) if (x == id) return true;
        return false;
    }

    /** Plans a barrier-safe route from where we are to the target, then follows it. */
    private void startAutoDrive(Pose target, String name) {
        Pose from = follower.pose();
        LaunchRoutePlanner.Route route = LaunchRoutePlanner.plan(from.x(), from.y(), target.x(), target.y());

        if (route == null) {
            // Too close to a barrier corner to find a safe route. Do nothing; tell the driver.
            routeMessage = "NO SAFE ROUTE: drive away from the barrier and try again";
            gamepad1.rumble(400);
            return;
        }

        Path path;
        if (route.direct) {
            // Finish turning by 70% of the way, so the robot arrives settled and aimed.
            path = Paths.line(from, target).linear(from, target, 0.7);
        } else {
            // Turn to the target heading on the first leg, then hold it on the second.
            Pose waypoint = PF.of(route.waypointX, route.waypointY, Math.toDegrees(target.heading()));
            path = Paths.path(
                    Paths.line(from, waypoint).linear(from, waypoint, 0.7),
                    Paths.line(waypoint, target).constant(target)
            );
        }

        follower.follow(path);
        autoMode = true;
        autoTarget = target;
        autoTargetName = name;
        routeMessage = route.toString();

        // Start spinning up on the way, if the launcher is off.
        if (launcherTarget == 0) {
            launcherTarget = Mechanisms.POLLEN_VELOCITY;
        }
    }

    private final ElapsedTime yHeldTimer = new ElapsedTime();
    private boolean resetDoneThisHold = false;
    /** BACK: tell Pedro the robot is sitting exactly at the auton start spot. */
    private void handlePoseReset() {
        if(!gamepad1.y){
            yHeldTimer.reset();
            resetDoneThisHold = false;
        }
        boolean yLongPress = gamepad1.y && !resetDoneThisHold && yHeldTimer.seconds() > 1.0;
        if(yLongPress || gamepad1.backWasPressed()){
            resetDoneThisHold = true;
            follower.setPose(RESET_POSE);
            autoMode = false;
            routeMessage = "Pose reset to auton start spot";
            gamepad1.rumble(300);
        }

//        if (gamepad1.backWasPressed()) {
//            follower.setPose(RESET_POSE);
//            autoMode = false;
//            routeMessage = "Pose reset to auton start spot";
//            gamepad1.rumble(150);
//        }
    }

    /** True when holding the launch spot within the tolerances. */
    private boolean inPosition() {
        if (!autoMode || autoTarget == null || !follower.holding()) return false;
        Pose p = follower.pose();
        double distance = Math.hypot(p.x() - autoTarget.x(), p.y() - autoTarget.y());
        double headingError = Math.toDegrees(Math.abs(
                Math.atan2(Math.sin(p.heading() - autoTarget.heading()),
                           Math.cos(p.heading() - autoTarget.heading()))));
        return distance <= IN_POSITION_INCHES && headingError <= IN_POSITION_DEGREES;
    }

    // ============================================================================================
    //  SCORING (either gamepad)
    // ============================================================================================
    private void handleLauncher() {
        if (gamepad1.aWasPressed() | gamepad2.aWasPressed()) {  // single | so BOTH get checked
            launcherTarget = (launcherTarget == Mechanisms.POLLEN_VELOCITY) ? 0 : Mechanisms.POLLEN_VELOCITY;
        } else if (gamepad1.bWasPressed() | gamepad2.bWasPressed()) {
            launcherTarget = (launcherTarget == Mechanisms.NECTAR_VELOCITY) ? 0 : Mechanisms.NECTAR_VELOCITY;
        }
        mech.setLauncherVelocity(launcherTarget);
    }

    private void handleIntakeAndFiring() {
        boolean fireHeld = gamepad1.x || gamepad2.x;
        boolean readyToFire = mech.isLauncherReady() && (!autoMode || inPosition());

        // Little buzz on BOTH gamepads the moment it's OK to shoot
        // (so it works with one driver or two).
        if (readyToFire && !wasReadyToFire) {
            gamepad1.rumble(120);
            gamepad2.rumble(120);
        }
        wasReadyToFire = readyToFire;

        boolean feeding = fireHeld && readyToFire;
        mech.setFeeding(feeding);
        if (!feeding) {
            double intake = (gamepad1.right_trigger - gamepad1.left_trigger)
                    + (gamepad2.right_trigger - gamepad2.left_trigger);
            // Reverse (left trigger) also runs the windmill backwards: see Mechanisms.setIntakeManual.
            mech.setIntakeManual(Range.clip(intake, -1, 1));
        }
    }

    @Override
    public void stop() {
        mech.stopAll();
        if (limelight != null) limelight.stop();
    }

    // ============================================================================================
    //  TELEMETRY
    // ============================================================================================
    private void showTelemetry() {
        Pose p = follower.pose();
        String mode = !autoMode ? "MANUAL"
                : follower.holding() ? "HOLDING " + autoTargetName
                : "DRIVING TO " + autoTargetName;

        telemetry.addData("Mode", mode);
        if (!routeMessage.isEmpty()) telemetry.addData("Route", routeMessage);
        telemetry.addData("Fire", mech.isLauncherReady()
                ? (autoMode && !inPosition() ? "wait: getting into position" : "READY")
                : (launcherTarget == 0 ? "launcher off (A / B)" : "spinning up"));
        telemetry.addData("Launcher", "%.0f / %.0f", mech.getLauncherVelocity(), launcherTarget);
        telemetry.addData("Launcher amps", "%.1f", mech.getLauncherAmps());
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        if (limelight != null) {
            telemetry.addData("Tags seen", tagsSeen.isEmpty() ? "none" : tagsSeen);
            telemetry.addData("Our cell in view", cellInView.isEmpty() ? "none" : cellInView);
        }
    }
}
