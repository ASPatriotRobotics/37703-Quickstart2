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
 *  STAGE A (always runs):  fire preloads -> garden (4 pollen) -> LEFT launch spot -> fire
 *  STAGE B (optional):     LEFT flower (4 pollen) -> back to the LEFT launch spot -> fire
 *  STAGE C (optional):     driver-wall flower (4 pollen)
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
 *  DRIVERS' VIEW (what comments and telemetry say): standing at our driver wall, the
 *  visualizer's TOP (y = 144) is on the drivers' LEFT and its BOTTOM (y = 0) on their RIGHT.
 *  Variable names still say top/bottom: topLaunch = the LEFT launch spot, parkTop = the LEFT
 *  park corner, topFlower = the LEFT flower, leftFlower = the DRIVER-WALL flower.
 *
 *  FIELD CONVENTION (Pedro / visualizer):
 *    x = 0 red driver wall (left), y = 0 bottom wall.
 *    Heading 0 = front faces +x, 90 = front faces up, 180 = front faces the left wall, -90 = down.
 *    Launcher fires out the REAR. Intake is on the FRONT.
 *    Pedro's linear heading always turns the short way, so normal angles are fine.
 *
 *  PRE-MATCH MENU (during INIT, gamepad 1):
 *    D-pad UP / DOWN    : start delay (0 / 3 / 5 s), to let a partner go first
 *    D-pad LEFT / RIGHT : park slot (LEFT corner of the zone or RIGHT corner)
 *
 *  All coordinates measured from a visualizer screenshot (about +/- 2 in).
 *  Check every path in the visualizer by watching the ROBOT OUTLINE, not the path line.
 * ============================================================================================
 */
@Autonomous(name = "Main Auton (Pedro)", group = "Competition", preselectTeleOp = "Pedro TeleOp")
public class MainAuton extends LinearOpMode {

    // ---------------- STAGE SWITCHES ----------------
    private static final boolean STAGE_B_ENABLED = false;  // LEFT flower
    private static final boolean STAGE_C_ENABLED = false;  // driver-wall flower

    // ---------------- TIME BUDGET (seconds) — replace with measured times ----------------
    private static final double AUTON_LENGTH_S = 30.0;
    private static final double STAGE_B_EST_S  = 7.0;
    private static final double STAGE_C_EST_S  = 6.0;
    private static final double PARK_EST_S     = 3.5;
    private static final double SAFETY_S       = 1.0;

    // ---------------- TIMING AT PICKUPS ----------------
    // (Launcher speeds, fire time, and feeding live in Mechanisms.java, tunable from FTC Dashboard.)
    private static final long GARDEN_SWEEP_EXTRA_MS = 1500; // intake keeps running after the sweep
    // Robot CENTER height (y) for the garden sweep. 8.0 = robot side touching the RIGHT wall
    // (16" robot). Lower = intake closer to the pollen. TUNE: try 8.5, then 8.25 if still missing.
    private static final double GARDEN_LANE_Y = 7.5;
    private static final long FLOWER_LOAD_MS = 2000;       // time at a flower with intake running

    // ---------------- MENU OPTIONS ----------------
    private static final int[] DELAY_CHOICES_MS = {0, 3000, 5000};
    private int delayIndex = 0;
    private boolean parkTopCorner = true;

    // ---------------- POSES ----------------
    private final PoseFactory pf = PoseFactory.degrees();

    // Start: against the RIGHT wall, front facing it, rear at the hive's RIGHT side. Fire preloads here.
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
    // Waypoint on the drivers' side of the barrier, past its LEFT end (barrier x ~47-50, y ~51-93).
    private final Pose waypoint       = pf.of(32, 105, 180);

    // ---------------- ROUTE TO THE LEFT LAUNCH SPOT ----------------
    // true  = straight UNDER the hive, between its legs (stays on our half, away from the partner).
    // false = the old wide route around the barrier through the waypoint (32, 105).
    private static final boolean ROUTE_UNDER_HIVE = true;
    // x of the CENTER of the opening between the hive legs. MEASURE ON THE FIELD and set it to
    // the middle of the opening. The robot is 16" wide, so it fills x = LANE_X - 8 to LANE_X + 8.
    // Limits: barrier inner face ~x 50, field mid-line x 72 (never cross it in auton).
    private static final double LANE_X = 60;
    // Speed limit (inches/second) only while passing between the legs, so a small error
    // scrapes instead of slams. Raise it once the lane is proven.
    private static final double HIVE_LANE_SPEED = 30;
    // Pull off the wall after the sweep, still holding 180 (no turning near the wall).
    private final Pose offGarden      = pf.of(28, 16, 180);
    // Below the hive, already turned to 90 and lined up with the lane (hive starts ~y 51).
    private final Pose belowHive      = pf.of(LANE_X, 30, 90);
    // Above the hive (top ~y 98): the robot's back edge has cleared the legs here.
    private final Pose aboveHive      = pf.of(LANE_X, 108, 90);
    // LEFT launch spot: front faces the LEFT wall, rear at the hive's LEFT side. Clear of the LEFT flower.
    private final Pose topLaunch      = pf.of(62, 132, 90);
    // LEFT flower (on the LEFT wall), toward the drivers from the LEFT launch spot. Intake faces it. TUNE on the field.
    private final Pose topFlower      = pf.of(45, 127, 90);
    // Stage B arcs: a point straight OUT from the flower, so the robot drives straight in and backs
    // straight out instead of sliding sideways into the flower base. Built from topFlower, so
    // tuning topFlower moves it too. FLOWER_BACKOFF = how far out (bigger = longer straight run).
    private static final double FLOWER_BACKOFF = 11;
    private final Pose belowFlower    = pf.of(topFlower.x(), topFlower.y() - FLOWER_BACKOFF, 90);
    // Second control point: off the LEFT wall from the launch spot, so leaving/arriving backs off the wall first.
    private final Pose besideLaunch   = pf.of(topLaunch.x() - 4, topLaunch.y() - 12, 90);
    // Slow final creep: the arc stops FLOWER_CREEP_IN inches short of topFlower, then the robot
    // inches straight in at FLOWER_CREEP_SPEED (inches/second) with the intake running.
    private static final double FLOWER_CREEP_IN = 4;
    private static final double FLOWER_CREEP_SPEED = 10;
    private final Pose flowerStaging  = pf.of(topFlower.x(), topFlower.y() - FLOWER_CREEP_IN, 90);
    // Driver-wall flower (on our own driver wall): intake faces that wall. TUNE x on the field.
    private final Pose leftFlower     = pf.of(13, 48, 180);
    // Park: only a corner inside the red zone (x 0-10.5, y 96-121), ~4.5" deep x 6" along the wall.
    // (Heading here is ignored: the robot parks facing whichever way it arrived.)
    private final Pose parkTop        = pf.of(14, 123, 180); // LEFT corner: robot covers y 115-131
    private final Pose parkBottom     = pf.of(14, 94, 180);  // RIGHT corner: robot covers y 86-102

    // ---------------- PATHS ----------------
    private Path startToOffWall()          { return Paths.line(start, offWall).constant(start); }
    private Path offWallToGardenApproach() { return Paths.line(offWall, gardenApproach).linear(offWall, gardenApproach); }
    private Path approachToLineUp()        { return Paths.line(gardenApproach, gardenLineUp).constant(gardenApproach); }
    private Path gardenSweepPath()         { return Paths.line(gardenLineUp, gardenSweep).constant(gardenSweep); }
    private Path gardenToWaypoint()        { return Paths.line(gardenSweep, waypoint).constant(waypoint); }
    // Under-the-hive route: off the wall, turn in open space below the hive, straight up the lane.
    private Path gardenToOffGarden()       { return Paths.line(gardenSweep, offGarden).constant(gardenSweep); }
    private Path offGardenToBelowHive()    { return Paths.line(offGarden, belowHive).linear(offGarden, belowHive, 0.7); }
    private Path throughHive()             { return Paths.line(belowHive, aboveHive).constant(belowHive)
                                                  .with(Constants.foresightConfig.maxVelocityConstraint.at(HIVE_LANE_SPEED)); }
    private Path aboveHiveToTopLaunch()    { return Paths.line(aboveHive, topLaunch).constant(topLaunch); }
    // Finish the 90-degree turn by 70% of the path, so the robot arrives settled and aimed.
    private Path waypointToTopLaunch()     { return Paths.line(waypoint, topLaunch).linear(waypoint, topLaunch, 0.7); }

    // A Bezier curve LEAVES heading toward its first control point and ARRIVES coming from its last one.
    // In:  leaves toward besideLaunch (off the wall), arrives from belowFlower (straight into the flower).
    private Path topLaunchToFlower()       { return Paths.curve(topLaunch, besideLaunch, belowFlower, flowerStaging).constant(topLaunch); }
    // The last few inches, straight in and slow. The speed limit applies to this path only.
    private Path creepIntoFlower()         { return Paths.line(flowerStaging, topFlower).constant(topFlower)
                                                  .with(Constants.foresightConfig.maxVelocityConstraint.at(FLOWER_CREEP_SPEED)); }
    // Out: leaves toward belowFlower (straight back out of the flower), arrives at launch from besideLaunch.
    private Path topFlowerToLaunch()       { return Paths.curve(topFlower, belowFlower, besideLaunch, topLaunch).constant(topLaunch); }

    // Through the waypoint again: a straight line from topLaunch to leftFlower would graze the barrier.
    private Path topLaunchToWaypoint()     { return Paths.line(topLaunch, waypoint).linear(topLaunch, waypoint, 0.7); }
    private Path waypointToLeftFlower()    { return Paths.line(waypoint, leftFlower).constant(leftFlower); }

    private Path parkPath(Location from) {
        Pose fromPose = (from == Location.LEFT_FLOWER) ? leftFlower : topLaunch;
        Pose to = parkTopCorner ? parkTop : parkBottom;
        // No turning: the robot is square, so the zone overlap is the same whichever way it faces,
        // and turning while passing the LEFT flower would swing a corner into it.
        if (from == Location.TOP_LAUNCH && parkTopCorner) {
            // A straight line from the LEFT launch spot to the LEFT corner skims the flower base, so
            // swing out AROUND it: the curve bends toward this control point, 17" out from the flower.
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

                // To the LEFT launch spot, spinning up on the way (see ROUTE_UNDER_HIVE).
                ROUTE_UNDER_HIVE ? sequential(
                        follow(follower, gardenToOffGarden()),
                        follow(follower, offGardenToBelowHive()),
                        follow(follower, throughHive()),
                        parallel(
                                follow(follower, aboveHiveToTopLaunch()),
                                mech.spinUp(Mechanisms.AUTON_VELOCITY)
                        )
                ) : sequential(
                        follow(follower, gardenToWaypoint()),
                        parallel(
                                follow(follower, waypointToTopLaunch()),
                                mech.spinUp(Mechanisms.AUTON_VELOCITY)
                        )
                ),
                mech.fire(Mechanisms.AUTON_VELOCITY),
                mech.stopLauncher()
        );
    }

    private Command stageB() {
        return sequential(
                mech.intakeCmd(1.0),
                follow(follower, topLaunchToFlower()),
                follow(follower, creepIntoFlower()),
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
            telemetry.addData("Park slot", "%s   (D-pad left/right)", parkTopCorner ? "LEFT corner" : "RIGHT corner");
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

            // Only save while auton is really running: once stop is requested, the hardware
            // may already be shutting down and reading zeros.
            if (opModeIsActive()) {
                PoseStorage.save(follower.pose(), "MainAuton");
            }
        }
        mech.stopAll();
    }
}
