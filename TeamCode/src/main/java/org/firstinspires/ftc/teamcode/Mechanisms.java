package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/*
 * ============================================================================================
 *  MECHANISMS — everything on the robot EXCEPT driving.
 * ============================================================================================
 *  Driving (motors, Pinpoint, Foresight) lives in pedro/Constants.java.
 *  Every OpMode makes ONE of these:   mech = new Mechanisms(hardwareMap);
 *
 *  LIVE TUNING: the "public static" values below show up in FTC Dashboard under "Mechanisms"
 *  (connect to the robot's Wi-Fi, open http://192.168.43.1:8080/dash). Change a value while the
 *  robot runs, watch the result, then COPY THE GOOD VALUE BACK INTO THIS FILE (dashboard changes
 *  are lost when the robot restarts).
 *
 *  Launcher velocities are in encoder ticks/second (28 ticks per motor revolution,
 *  so RPM = ticks/sec * 60 / 28). Values below are from the OLD flywheel: retune for the 30A wheel.
 * ============================================================================================
 */
@Config
public class Mechanisms {

    // ---------------- HARDWARE NAMES (must match the Driver Station configuration) ----------------
    public static final String INTAKE = "intake";
    public static final String LAUNCHER = "launcher";
    public static final String WINDMILL = "windmillServo";
    public static final String LEFT_INTAKE_SERVO = "left_intake_servo";
    public static final String RIGHT_INTAKE_SERVO = "right_intake_servo";

    // ---------------- LAUNCHER (live-tunable) ----------------
    public static double LAUNCHER_P = 40;
    public static double LAUNCHER_I = 0;
    public static double LAUNCHER_D = 0;
    public static double LAUNCHER_F = 12.5;

    public static double AUTON_VELOCITY = 1140;   // auton shots
    public static double POLLEN_VELOCITY = 1160;  // teleop "A"
    public static double NECTAR_VELOCITY = 1200;  // teleop "B"

    // "Ready to fire" = within this many ticks/sec BELOW the current target.
    // (Replaces the old fixed 1070 gate, which was too loose for faster targets,
    //  and the "12" in the old teleops, which was a bug.)
    public static double READY_MARGIN = 70;

    // Never wait longer than this for spin-up in auton.
    public static long SPIN_UP_TIMEOUT_MS = 2000;

    // ---------------- FEEDING (live-tunable) ----------------
    public static double WINDMILL_FEED_POWER = -1.0;
    public static double INTAKE_ASSIST_WHILE_FEEDING = 0.5;
    public static double FIRE_SECONDS = 3.5;  // shorten once you know how fast a full hopper empties
    // When the driver REVERSES the intake, the windmill turns backwards too, at this fraction of the
    // trigger (1.0 = as hard as the trigger is pulled, 0 = windmill stays still).
    public static double WINDMILL_REVERSE_SCALE = 1.0;

    // ---------------- HARDWARE ----------------
    public final DcMotor intake;
    public final DcMotorEx launcher;
    public final CRServo windmill;
    public final CRServo leftIntakeServo;
    public final CRServo rightIntakeServo;

    private double launcherTarget = 0;
    private double lastP = Double.NaN, lastI = Double.NaN, lastD = Double.NaN, lastF = Double.NaN;

    public Mechanisms(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, INTAKE);
        launcher = hardwareMap.get(DcMotorEx.class, LAUNCHER);
        windmill = hardwareMap.get(CRServo.class, WINDMILL);
        leftIntakeServo = hardwareMap.get(CRServo.class, LEFT_INTAKE_SERVO);
        rightIntakeServo = hardwareMap.get(CRServo.class, RIGHT_INTAKE_SERVO);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmill.setDirection(DcMotorSimple.Direction.FORWARD);

        applyLauncherPidfIfChanged();
        stopAll();
    }

    // ================= PLAIN METHODS (use these in TeleOp) =================

    /** Intake motor and both intake servos together. Positive = in. */
    public void setIntake(double power) {
        intake.setPower(power);
        leftIntakeServo.setPower(power);
        rightIntakeServo.setPower(power);
    }

    /**
     * Driver-controlled intake (TeleOp triggers). Same as setIntake, plus: when the intake runs in
     * REVERSE (power below 0), the windmill turns BACKWARDS too, opposite its firing direction,
     * so jammed pieces come back out. Otherwise the windmill is left alone (stopped unless firing).
     */
    public void setIntakeManual(double power) {
        setIntake(power);
        if (power < 0) {
            // power is negative, so power * WINDMILL_FEED_POWER has the OPPOSITE sign of the feed:
            // feed -1.0 and trigger -0.8 give +0.8, i.e. backwards.
            windmill.setPower(power * WINDMILL_FEED_POWER * WINDMILL_REVERSE_SCALE);
        }
    }

    /** Sets the launcher's target speed (0 = off). Safe to call every loop. */
    public void setLauncherVelocity(double ticksPerSecond) {
        applyLauncherPidfIfChanged();  // picks up Dashboard PIDF changes live
        if (ticksPerSecond != launcherTarget) {
            launcherTarget = ticksPerSecond;
            launcher.setVelocity(ticksPerSecond);
        }
    }

    public double getLauncherTarget() {
        return launcherTarget;
    }

    public double getLauncherVelocity() {
        return launcher.getVelocity();
    }

    public double getLauncherAmps() {
        return launcher.getCurrent(CurrentUnit.AMPS);
    }

    /** True when the launcher is on and close enough to its target to shoot. */
    public boolean isLauncherReady() {
        return launcherTarget > 0 && getLauncherVelocity() >= launcherTarget - READY_MARGIN;
    }

    /** Runs (or stops) the windmill feed, with the intake helping push elements through. */
    public void setFeeding(boolean on) {
        windmill.setPower(on ? WINDMILL_FEED_POWER : 0);
        if (on) setIntake(INTAKE_ASSIST_WHILE_FEEDING);
    }

    public void stopAll() {
        launcherTarget = -1;  // force the next setLauncherVelocity(0) to actually send
        setLauncherVelocity(0);
        windmill.setPower(0);
        setIntake(0);
    }

    private void applyLauncherPidfIfChanged() {
        if (LAUNCHER_P != lastP || LAUNCHER_I != lastI || LAUNCHER_D != lastD || LAUNCHER_F != lastF) {
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));
            lastP = LAUNCHER_P;
            lastI = LAUNCHER_I;
            lastD = LAUNCHER_D;
            lastF = LAUNCHER_F;
        }
    }

    // ================= IVY COMMANDS (use these in Auton) =================

    public Command spinUp(double ticksPerSecond) {
        return instant(() -> setLauncherVelocity(ticksPerSecond));
    }

    public Command stopLauncher() {
        return instant(() -> setLauncherVelocity(0));
    }

    public Command intakeCmd(double power) {
        return instant(() -> setIntake(power));
    }

    /** Spin up (with a timeout so auton never hangs), feed for FIRE_SECONDS, then stop feeding. */
    public Command fire(double ticksPerSecond) {
        return sequential(
                spinUp(ticksPerSecond),
                race(
                        waitUntil(this::isLauncherReady),
                        waitMs(SPIN_UP_TIMEOUT_MS)
                ),
                instant(() -> setFeeding(true)),
                waitMs((long) (FIRE_SECONDS * 1000)),
                instant(() -> {
                    setFeeding(false);
                    setIntake(0);
                })
        );
    }
}
