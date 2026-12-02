package org.firstinspires.ftc.teamcode.opmodes.auton;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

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
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Autonomous(name = "AutoPath1", group = "Autonomous")
public class AutoPath1 extends LinearOpMode {

    private Follower follower;
    private List<LynxModule> allHubs;

    // Scoring & Intake Hardware
    private DcMotor intake;
    private DcMotorEx launcher;
    private CRServo windmillServo;
    private CRServo leftIntakeServo;
    private CRServo rightIntakeServo;

    // Launcher Velocity Constants (matching your tuned values)
    public static final int LAUNCHER_TARGET_VELOCITY = 1140;
    public static final int LAUNCHER_MIN_VELOCITY = 1070;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // NOTE: Adjust coordinates so X and Y stay at least ~8-9" inside [0, 144] to avoid wall hits!
    private final Pose start  = poseFactory.of(56.0, 9.0, 0.0);
    private final Pose point1 = poseFactory.of(10.0, 10.0, -90.0);   // Pulled in from (0.46, 2.75)
    private final Pose point2 = poseFactory.of(56.5, 134.0, 90.0);    // Pulled in from Y=137.56 (Garden pickup)
    private final Pose point3 = poseFactory.of(47.1, 134.0, 90.0);     // Pulled in from Y=135.93 (Shoot)
    private final Pose point4 = poseFactory.of(56.7, 134.0, 90);  // Pulled in from Y=136.86 (Flower load)
    private final Pose point5 = poseFactory.of(10.0, 46.9, 60.2);     // Pulled in from X=5.11 (Shoot)
    private final Pose point6 = poseFactory.of(56.0, 9.0, 0.0);    // Pulled in from Y=7.64 (Flower load)
    private final Pose point7 = poseFactory.of(10.0, 98.0, -60.4);    // Pulled in from X=3.52 (Shoot)

    // --- REUSABLE MECHANISM COMMANDS ---

    /** Starts flywheel spin-up immediately without blocking path driving */
    private Command startLauncherSpinUp() {
        return instant(() -> launcher.setVelocity(LAUNCHER_TARGET_VELOCITY));
    }

    private Command stopLauncher() {
        return instant(() -> launcher.setVelocity(0));
    }

    private Command setIntakePower(double power) {
        return instant(() -> {
            intake.setPower(power);
            leftIntakeServo.setPower(power);
            rightIntakeServo.setPower(power);
        });
    }

    private Command firePollen(double feedSeconds) {
        return sequential(
                startLauncherSpinUp(),
                race(
                        waitUntil(() -> launcher.getVelocity() >= LAUNCHER_MIN_VELOCITY),
                        waitMs(2000) // 2.0 second spin-up safety timeout
                ),
                instant(() -> {
                    windmillServo.setPower(-1.0);
                    intake.setPower(0.5);
                    leftIntakeServo.setPower(0.5);
                    rightIntakeServo.setPower(0.5);
                }),
                waitMs((long) (feedSeconds * 1000)),
                instant(() -> {
                    windmillServo.setPower(0);
                    intake.setPower(0);
                    leftIntakeServo.setPower(0);
                    rightIntakeServo.setPower(0);
                })
        );
    }



    // --- AUTONOMOUS ROUTINE ---
    public Command autoRoutine() {
        return sequential(
                // Example: Drive path1 while pre-spinning the launcher in parallel!

                // Fire preloaded pollen for 3.0 seconds once at path1
                firePollen(3.0),
                stopLauncher(),
                parallel(
                        follow(follower, path1()),
                        setIntakePower(1.0)
                ),

                setIntakePower(0.0)/*,

                // Example: Turn on intake while driving path2 to collect more elements
                parallel(
                        follow(follower, path2()),
                        startLauncherSpinUp()
                ),
                firePollen(3.0),
                stopLauncher(),

                // Continue remaining paths (insert firePollen(3.0) / setIntakePower(...) at your scoring & pickup points!)
                parallel(
                        follow(follower, path3()),
                        setIntakePower(1.0)
                ),
                setIntakePower(0.0),

                parallel(
                    follow(follower, path4()),
                    startLauncherSpinUp()
                ),

                firePollen(3.0),
                stopLauncher(),


                parallel(
                        follow(follower, path5()),
                        setIntakePower(1.0)
                ),

                setIntakePower(0.0),

                parallel(
                        follow(follower, path6()),
                        startLauncherSpinUp()
                ),
                firePollen(3.0),
                stopLauncher(),


                follow(follower, path7()) */
        );
    }


    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Enable manual bulk caching for fast loop times
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Initialize Pedro Pathing Follower
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Initialize Mechanisms
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        intake.setZeroPowerBehavior(BRAKE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.FORWARD);

        // Zero all actuators on init
        launcher.setVelocity(0);
        windmillServo.setPower(0);
        intake.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);

        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            for (LynxModule hub : allHubs) {
                hub.clearBulkCache();
            }

            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Launcher Vel", launcher.getVelocity());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        PoseStorage.currentPose = follower.pose();
    }

    public Path path1() {
        return Paths.line(start, point1).tangent();
    }

    public Path path2() {
        return Paths.line(point1, point2).tangent();
    }

    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).reverseTangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).reverseTangent();
    }

    public Path path7() {
        return Paths.line(point6, point7).reverseTangent();
    }
}
