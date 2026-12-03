package org.firstinspires.ftc.teamcode.opmodes.auton;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Mechanisms;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/*
 * ============================================================================================
 *  MAIN AUTON — BioBuzz, Pedro Pathing 3
 * ============================================================================================
 *
 *  STAGE A (always runs):  fire preloads -> garden (4 pollen) -> top launch -> fire
 *  STAGE B (optional):     strafe to top flower (4 pollen) -> strafe back -> fire
 *  STAGE C (optional):     left-wall flower (4 pollen)
 *  PARK   (always last):   just a corner of the robot in the red zone, so a partner fits too
 *
 *  After each stage, a TIME CHECKPOINT decides: is there time for the next stage AND parking?
 *  If not, it parks. Turn stages B and C on (STAGE_B_ENABLED / STAGE_C_ENABLED) only after each
 *  one works by itself, and replace the time estimates with times measured on the robot
 *  (the "Step times" telemetry line shows them).
 *
 *  ONE FILE FOR BOTH ALLIANCES: this year's field is rotated 180 degrees, so the same numbers
 *  work for red and blue. Place the robot by its position relative to the drivers' wall.
 *
 *  FIELD CONVENTION (Pedro / visualizer):
 *    x = 0 red driver wall (left), y = 0 bottom wall.
 *    Heading 0 = front faces +x, 90 = front faces up, 180 = front faces the left wall, -90 = down.
 *    Launcher fires out the REAR. Intake is on the FRONT.
 *    Pedro's linear heading always turns the short way, so normal angles are fine.
 *
 *  PRE-MATCH MENU (during INIT, gamepad 1):
 *    D-pad UP / DOWN    : start delay (0 / 3 / 5 s), to let a partner go first
 *    D-pad LEFT / RIGHT : park slot (TOP corner of the zone or BOTTOM corner)
 *
 *  All coordinates measured from a visualizer screenshot (about +/- 2 in).
 *  Check every path in the visualizer by watching the ROBOT OUTLINE, not the path line.
 * ============================================================================================
 */
@Autonomous(name = "Main Auton (Pedro)", group = "Competition", preselectTeleOp = "Pedro TeleOp")
public class MainAuton extends LinearOpMode {

    // ---------------- STAGE SWITCHES ----------------
    private static final boolean STAGE_B_ENABLED = true;  // top flower
    private static final boolean STAGE_C_ENABLED = false;  // left-wall flower

    // ---------------- TIME BUDGET (seconds) — replace with measured times ----------------
    private static final double AUTON_LENGTH_S = 30.0;
    private static final double STAGE_B_EST_S  = 7.0;
    private static final double STAGE_C_EST_S  = 6.0;
    private static final double PARK_EST_S     = 3.5;
    private static final double SAFETY_S       = 1.0;

    // ---------------- TIMING AT PICKUPS ----------------
    // (Launcher speeds, fire time, and feeding live in Mechanisms.java, tunable from FTC Dashboard.)
    private static final long GARDEN_SWEEP_EXTRA_MS = 1500; // intake keeps running after the sweep
    // Robot CENTER height (y) for the garden sweep. 8.0 = robot side touching the bottom wall
    // (16" robot). Lower = intake closer to the pollen. TUNE: try 8.5, then 8.25 if still missing.
    private static final double GARDEN_LANE_Y = 7.5;
    private static final long FLOWER_LOAD_MS = 2000;       // time at a flower with intake running

    // ---------------- MENU OPTIONS ----------------
    private static final int[] DELAY_CHOICES_MS = {0, 3000, 5000};
    private int delayIndex = 0;
    private boolean parkTopCorner = true;

    // ---------------- POSES ----------------
    private final PoseFactory pf = PoseFactory.degrees();

    // Start: against the bottom wall, front down, rear at the bottom of the hive. Fire preloads here.
    private final Pose start          = pf.of(55.78, 7.66, -90);
    // Back straight off the wall 7" BEFORE turning: a 16" square robot needs ~11.3" to spin.
    private final Pose offWall        = pf.of(55.78, 14.5, -90);
    // Finish the turn here, still far enough from the wall to spin safely.
    private final Pose gardenApproach = pf.of(26, 13, 180);
    // Slide straight down to the wall lane BEFORE the intake reaches the pollen (x ~2-10),
    // so the whole sweep runs along the wall. Front of robot is at x = 22 - 8 = 14 here.
    private final Pose gardenLineUp   = pf.of(22, GARDEN_LANE_Y, 180);
    // Sweep left through the row with the intake on, staying in the wall lane.
    private final Pose gardenSweep    = pf.of(9, GARDEN_LANE_Y, 180);
    // Waypoint above/left of the hive's non-traversable barrier (x ~47-50, y ~51-93).
    private final Pose waypoint       = pf.of(32, 105, 180);
    // Top launch: front up, rear down at the hive. Clear of the top-wall flower (x ~44-51).
    private final Pose topLaunch      = pf.of(62, 132, 90);
    // Top-wall flower: strafe left from topLaunch; intake (front) faces the flower. TUNE y on the field.
    private final Pose topFlower      = pf.of(45, 127, 90);
    // Stage B arcs: a point straight BELOW the flower, so the robot drives straight in and backs
    // straight out instead of sliding sideways into the flower base. Built from topFlower, so
    // tuning topFlower moves it too. FLOWER_BACKOFF = how far below (bigger = longer straight run).
    private static final double FLOWER_BACKOFF = 11;
    private final Pose belowFlower    = pf.of(topFlower.x(), topFlower.y() - FLOWER_BACKOFF, 90);
    // Second control point: down and in from topLaunch, so leaving/arriving at launch backs off the wall first.
    private final Pose besideLaunch   = pf.of(topLaunch.x() - 4, topLaunch.y() - 12, 90);
    // Left-wall flower: intake faces the left wall. TUNE x on the field.
    private final Pose leftFlower     = pf.of(13, 48, 180);
    // Park: only a corner inside the red zone (x 0-10.5, y 96-121), ~4.5" deep x 6" along the wall.
    // (Heading here is ignored: the robot parks facing whichever way it arrived.)
    private final Pose parkTop        = pf.of(14, 123, 180); // robot covers y 115-131
    private final Pose parkBottom     = pf.of(14, 94, 180);  // robot covers y 86-102

    // ---------------- PATHS ----------------
    private Path startToOffWall()          { return Paths.line(start, offWall).constant(start); }
    private Path offWallToGardenApproach() { return Paths.line(offWall, gardenApproach).linear(offWall, gardenApproach); }
    private Path approachToLineUp()        { return Paths.line(gardenApproach, gardenLineUp).constant(gardenApproach); }
    private Path gardenSweepPath()         { return Paths.line(gardenLineUp, gardenSweep).constant(gardenSweep); }
    private Path gardenToWaypoint()        { return Paths.line(gardenSweep, waypoint).constant(waypoint); }
    // Finish the 90-degree turn by 70% of the path, so the robot arrives settled and aimed.
    private Path waypointToTopLaunch()     { return Paths.line(waypoint, topLaunch).linear(waypoint, topLaunch, 0.7); }

    // A Bezier curve LEAVES heading toward its first control point and ARRIVES coming from its last one.
    // In:  leaves toward besideLaunch (down, off the wall), arrives from belowFlower (straight up into the flower).
    private Path topLaunchToFlower()       { return Paths.curve(topLaunch, besideLaunch, belowFlower, topFlower).constant(topLaunch); }
    // Out: leaves toward belowFlower (straight back out of the flower), arrives at launch from besideLaunch.
    private Path topFlowerToLaunch()       { return Paths.curve(topFlower, belowFlower, besideLaunch, topLaunch).constant(topLaunch); }

    // Through the waypoint again: a straight line from topLaunch to leftFlower would graze the barrier.
    private Path topLaunchToWaypoint()     { return Paths.line(topLaunch, waypoint).linear(topLaunch, waypoint, 0.7); }
    private Path waypointToLeftFlower()    { return Paths.line(waypoint, leftFlower).constant(leftFlower); }

    private Path parkPath(Location from) {
        Pose fromPose = (from == Location.LEFT_FLOWER) ? leftFlower : topLaunch;
        Pose to = parkTopCorner ? parkTop : parkBottom;
        // No turning: the robot is square, so the zone overlap is the same whichever way it faces,
        // and turning while passing the top-wall flower would swing a corner into it.
        if (from == Location.TOP_LAUNCH && parkTopCorner) {
            // A straight line from topLaunch to the top corner skims the flower base, so dip
            // UNDER the flower: the curve bends toward this control point, 17" below the flower.
            Pose underFlower = pf.of(topFlower.x(), topFlower.y() - 17, 90);
            return Paths.curve(fromPose, underFlower, to).constant(fromPose);
        }
        return Paths.line(fromPose, to).constant(fromPose);
    }

    // ---------------- STAGES ----------------
    private Command stageA() {
        return sequential(
                waitMs(DELAY_CHOICES_MS[delayIndex]),

                // Preloads from the start pose (the known-good shot).
                mech.fire(Mechanisms.AUTON_VELOCITY),
                mech.stopLauncher(),

                // Garden: off the wall, turn toward the garden, sweep through the pollen.
                follow(follower, startToOffWall()),
                follow(follower, offWallToGardenApproach()),
                mech.intakeCmd(1.0),
                follow(follower, approachToLineUp()),
                follow(follower, gardenSweepPath()),
                waitMs(GARDEN_SWEEP_EXTRA_MS),
                mech.intakeCmd(0.0),

                // Around the barrier to the top side, spinning up on the way.
                follow(follower, gardenToWaypoint()),
                parallel(
                        follow(follower, waypointToTopLaunch()),
                        mech.spinUp(Mechanisms.AUTON_VELOCITY)
                ),
                mech.fire(Mechanisms.AUTON_VELOCITY),
                mech.stopLauncher()
        );
    }

    private Command stageB() {
        return sequential(
                mech.intakeCmd(1.0),
                follow(follower, topLaunchToFlower()),
                waitMs(FLOWER_LOAD_MS),
                mech.intakeCmd(0.0),
                parallel(
                        follow(follower, topFlowerToLaunch()),
                        mech.spinUp(Mechanisms.AUTON_VELOCITY)
                ),
                mech.fire(Mechanisms.AUTON_VELOCITY),
                mech.stopLauncher()
        );
    }

    private Command stageC() {
        return sequential(
                follow(follower, topLaunchToWaypoint()),
                mech.intakeCmd(1.0),
                follow(follower, waypointToLeftFlower()),
                waitMs(FLOWER_LOAD_MS),
                mech.intakeCmd(0.0)
        );
    }

    // ---------------- TIME CHECKPOINT ----------------
    private enum Location { TOP_LAUNCH, LEFT_FLOWER }

    private Location location = Location.TOP_LAUNCH;
    private boolean stepRunning = false;
    private boolean parkScheduled = false;
    private boolean stageBTried = false;
    private boolean stageCTried = false;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private String currentStep = "";
    private final StringBuilder stepLog = new StringBuilder();

    /** Starts a step and records where the robot ends up and how long it took. */
    private void runStep(String name, Command step, Location endsAt) {
        stepRunning = true;
        currentStep = name;
        stepTimer.reset();
        schedule(sequential(
                step,
                instant(() -> {
                    location = endsAt;
                    stepLog.append(name).append(String.format(" %.1fs  ", stepTimer.seconds()));
                    stepRunning = false;
                })
        ));
    }

    /** Called whenever no step is running: pick the next stage if it fits, otherwise park. */
    private void scheduleNextStep() {
        double remaining = AUTON_LENGTH_S - autoTimer.seconds();

        if (STAGE_B_ENABLED && !stageBTried && location == Location.TOP_LAUNCH) {
            stageBTried = true;
            if (remaining > STAGE_B_EST_S + PARK_EST_S + SAFETY_S) {
                runStep("B", stageB(), Location.TOP_LAUNCH);
                return;
            }
        }
        if (STAGE_C_ENABLED && !stageCTried && location == Location.TOP_LAUNCH) {
            stageCTried = true;
            if (remaining > STAGE_C_EST_S + PARK_EST_S + SAFETY_S) {
                runStep("C", stageC(), Location.LEFT_FLOWER);
                return;
            }
        }
        parkScheduled = true;
        runStep("Park", follow(follower, parkPath(location)), location);
    }

    // ---------------- HARDWARE ----------------
    private Follower follower;
    private List<LynxModule> allHubs;
    private Mechanisms mech;

    @Override
    public void runOpMode() {
        Scheduler.reset();

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        mech = new Mechanisms(hardwareMap);  // sets up and zeroes every mechanism

        // ---------- PRE-MATCH MENU (nothing moves during init) ----------
        while (opModeInInit()) {
            if (gamepad1.dpadUpWasPressed()) {
                delayIndex = (delayIndex + 1) % DELAY_CHOICES_MS.length;
            }
            if (gamepad1.dpadDownWasPressed()) {
                delayIndex = (delayIndex + DELAY_CHOICES_MS.length - 1) % DELAY_CHOICES_MS.length;
            }
            if (gamepad1.dpadLeftWasPressed() || gamepad1.dpadRightWasPressed()) {
                parkTopCorner = !parkTopCorner;
            }
            telemetry.addLine("=== MAIN AUTON — check before every match ===");
            telemetry.addData("Start delay", "%.0f s   (D-pad up/down)", DELAY_CHOICES_MS[delayIndex] / 1000.0);
            telemetry.addData("Park slot", "%s   (D-pad left/right)", parkTopCorner ? "TOP corner" : "BOTTOM corner");
            telemetry.addData("Stages", "A%s%s", STAGE_B_ENABLED ? " + B" : "", STAGE_C_ENABLED ? " + C" : "");
            telemetry.addLine("Robot: rear to our hive, front to the wall on the drivers' right.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        // ---------- RUN ----------
        autoTimer.reset();
        runStep("A", stageA(), Location.TOP_LAUNCH);

        while (opModeIsActive()) {
            for (LynxModule hub : allHubs) {
                hub.clearBulkCache();
            }
            follower.update();
            Scheduler.execute();

            if (!stepRunning && !parkScheduled) {
                scheduleNextStep();
            }

            telemetry.addData("Time", "%.1f s", autoTimer.seconds());
            telemetry.addData("Step", currentStep + (stepRunning ? " (running)" : " (done)"));
            telemetry.addData("Step times", stepLog.toString());
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.0f",
                    follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Launcher", "%.0f / %.0f  %s", mech.getLauncherVelocity(),
                    mech.getLauncherTarget(), mech.isLauncherReady() ? "READY" : "");
            telemetry.update();

            PoseStorage.currentPose = follower.pose();
        }
        mech.stopAll();
    }
}
