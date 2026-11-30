package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import java.util.List;
import com.pedropathing.drivetrain.DrivePowers;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "Experimental", group = "Pedro")

public class ExperimentalTeleOp extends OpMode{
    // Declare OpMode members.

    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private Follower follower;
    private Limelight3A limelight;
    private List<LynxModule> allHubs;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    // Update these two coordinates after driving to your ideal shooting spots in the lab:
    private final Pose LEFT_HIVE_POSE  = poseFactory.of(48.0, 125.0, 0.0);
    private final Pose RIGHT_HIVE_POSE = poseFactory.of(96.0, 125.0, 0.0);
    private double targetLauncherVel = 0;
    private boolean isAutoDriving = false;
    public static final int POLLEN_VELOCITY = 1160;
    public static final int NECTAR_VELOCITY = 1200;
    public static final int LAUNCHER_MIN_VELOCITY = 1070;
    public static final double kP_AIM = 0.032;


    @Override
    public void init() {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        follower = Constants.create(hardwareMap);
        Pose startPose = (PoseStorage.currentPose != null)
                ? PoseStorage.currentPose
                : poseFactory.of(0.0, 0.0, 0.0);
        follower.setPose(startPose);
        limelight = hardwareMap.get(Limelight3A.class, "os");
        limelight.pipelineSwitch(0);
        limelight.start();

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
        launcher.setVelocity(0);
        windmillServo.setPower(0);
        intake.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
    }

    public void start(){
        follower.manual();
    }
    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        follower.update();

        //Flywheel toggles
        if (gamepad1.aWasPressed()) {
            targetLauncherVel = (targetLauncherVel == POLLEN_VELOCITY) ? 0 : POLLEN_VELOCITY;
        } else if (gamepad1.bWasPressed()) {
            targetLauncherVel = (targetLauncherVel == NECTAR_VELOCITY) ? 0 : NECTAR_VELOCITY;
        }
        launcher.setVelocity(targetLauncherVel);

        // one-button go-to-hive goal (DPad Left / DPad Right) & Driver Override

        double forward = -gamepad1.left_stick_y;
        double strafe  = -gamepad1.left_stick_x;
        double turn    = -gamepad1.right_stick_x;
// Precision slow mode while holding right bumper
        if (gamepad1.right_bumper) {
            forward *= 0.45;
            strafe  *= 0.45;
            turn    *= 0.45;
        }
// Trigger auto-drive to Left or Right Hive shooting pose
        if (gamepad1.dpadLeftWasPressed()) {
            isAutoDriving = true;
            if (targetLauncherVel == 0) targetLauncherVel = POLLEN_VELOCITY;
            follower.follow(Paths.line(follower.pose(), LEFT_HIVE_POSE).linear(follower.pose(), LEFT_HIVE_POSE));
        } else if (gamepad1.dpadRightWasPressed()) {
            isAutoDriving = true;
            if (targetLauncherVel == 0) targetLauncherVel = POLLEN_VELOCITY;
            follower.follow(Paths.line(follower.pose(), RIGHT_HIVE_POSE).linear(follower.pose(), RIGHT_HIVE_POSE));
        }
// Touching any joystick immediately cancels auto-drive and restores manual control
        if (Math.abs(forward) > 0.08 || Math.abs(strafe) > 0.08 || Math.abs(turn) > 0.08) {
            if (isAutoDriving) {
                isAutoDriving = false;
                follower.manual();
            }
        }


        //Field-Centric Drive + Limelight 3A Auto-Aim (Left Bumper)

        if (!isAutoDriving) {
// Hold Left Bumper to lock heading onto visible Hive AprilTag cluster
            if (gamepad1.left_bumper) {
                LLResult res = limelight.getLatestResult();
                if (res != null && res.isValid()) {
                    double tx = res.getTx();
                    turn = -tx * kP_AIM;
                }
            }
            follower.manual(ManualDrive.fieldCentric(
                    new DrivePowers(forward, strafe, turn),
                    follower.pose().heading(),
                    0.0
            ));
        } else if (follower.currentPath() == null) {
            isAutoDriving = false;
        }

        //Intake, Safe Firing (X button) & Health Telemetry

        double intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        if (gamepad1.x && launcher.getVelocity() >= LAUNCHER_MIN_VELOCITY) {
            windmillServo.setPower(-1.0);
            intakePower = 0.5;
        } else {
            windmillServo.setPower(0.0);
        }
        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);
        PoseStorage.currentPose = follower.pose();
        telemetry.addData("Launcher Vel", "%.0f / %.0f", launcher.getVelocity(), targetLauncherVel);
        telemetry.addData("Launcher Amps", "%.2f A", launcher.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Pose", "X:%.1f Y:%.1f H:%.1f", follower.pose().x(), follower.pose().y(), follower.pose().heading());

    }

    public void stop(){
        launcher.setVelocity(0);
        windmillServo.setPower(0);
        intake.setPower(0);
        limelight.stop();
    }
}
