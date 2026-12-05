package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Mechanisms;

/*
 * ============================================================================================
 *  LAUNCHER TEST — diagnose a launcher that does nothing.
 * ============================================================================================
 *  Talks to the "launcher" motor DIRECTLY (not through Mechanisms), so it rules out our code.
 *
 *  GAMEPAD 1
 *    D-pad UP / DOWN ... raise / lower test power by 0.1 (starts at 0.3)
 *    A ................. OPEN-LOOP: run at that power, NO encoder, NO PIDF (pure "is it wired?")
 *    B ................. VELOCITY: run at POLLEN_VELOCITY using the encoder + PIDF (like the real code)
 *    X ................. STOP
 *    Y ................. flip motor direction (FORWARD / REVERSE)
 *    Left bumper ....... reset the encoder count to 0
 *
 *  HOW TO READ IT (in open-loop, A)
 *    Spins, encoder counts change ........ motor, wiring and encoder all good. Try B next.
 *    Spins, encoder stays at 0 ............ encoder cable missing / wrong port. (In B this
 *                                           makes the motor run away at full speed.)
 *    Doesn't spin, current ~0 A ........... no power reaching the motor: wrong hub/port in the
 *                                           config, loose/bad power plug, bad port, dead motor.
 *    Doesn't spin, current HIGH (2+ A) .... motor is powered but STALLED: the wheel is jammed
 *                                           (rubbing, too-tight shaft collar, belt/gear bind).
 *    Hums or twitches, barely moves ....... same as above, or power too low: raise it.
 *
 *  FTC DASHBOARD: everything below also goes to Dashboard (192.168.43.1:8080/dash on the robot's
 *  Wi-Fi). In the Graph panel, pick "graph_velocity", "graph_target" and "graph_amps" to watch
 *  the launcher live.
 * ============================================================================================
 */
@TeleOp(name = "Launcher Test", group = "Diagnostics")
@Disabled
public class LauncherTest extends OpMode {

    private DcMotorEx launcher;
    private double testPower = 0.3;
    private String mode = "STOPPED";
    private boolean reversed = false;
    private double peakAmps = 0;

    @Override
    public void init() {
        // Send telemetry to BOTH the Driver Station and FTC Dashboard.
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        launcher = hardwareMap.get(DcMotorEx.class, Mechanisms.LAUNCHER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setPower(0);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("=== LAUNCHER TEST === press START, then A to spin.");
        showWiringInfo();
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed())   testPower = Math.min(1.0, testPower + 0.1);
        if (gamepad1.dpadDownWasPressed()) testPower = Math.max(0.1, testPower - 0.1);

        if (gamepad1.yWasPressed()) {
            reversed = !reversed;
            launcher.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (gamepad1.leftBumperWasPressed()) {
            DcMotor.RunMode was = launcher.getMode();
            launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            launcher.setMode(was);
        }

        if (gamepad1.aWasPressed()) {
            mode = "OPEN-LOOP (no encoder)";
            peakAmps = 0;
            launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        } else if (gamepad1.bWasPressed()) {
            mode = "VELOCITY (encoder + PIDF)";
            peakAmps = 0;
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            launcher.setVelocity(Mechanisms.POLLEN_VELOCITY);
        } else if (gamepad1.xWasPressed()) {
            mode = "STOPPED";
            launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            launcher.setPower(0);
        }

        // Open-loop power follows the D-pad live.
        if (mode.startsWith("OPEN")) {
            launcher.setPower(testPower);
        }

        double amps = launcher.getCurrent(CurrentUnit.AMPS);
        peakAmps = Math.max(peakAmps, amps);

        telemetry.addData("Mode", mode);
        telemetry.addData("Test power (open-loop)", "%.1f   (D-pad up/down)", testPower);
        telemetry.addData("Power the hub reports", "%.2f", launcher.getPower());
        telemetry.addData("Encoder count", launcher.getCurrentPosition());
        telemetry.addData("Velocity (ticks/s)", "%.0f", launcher.getVelocity());
        telemetry.addData("Current now / peak", "%.2f A / %.2f A", amps, peakAmps);
        telemetry.addData("Over-current?", launcher.isOverCurrent() ? "YES" : "no");
        // Plain numbers (no text formatting) so Dashboard can graph them.
        telemetry.addData("graph_velocity", launcher.getVelocity());
        telemetry.addData("graph_target", mode.startsWith("VELOCITY") ? Mechanisms.POLLEN_VELOCITY : 0);
        telemetry.addData("graph_amps", amps);
        showWiringInfo();
    }

    @Override
    public void stop() {
        launcher.setPower(0);
    }

    /** Which hub and port the CONFIGURATION says the launcher is on. Check it matches the plug. */
    private void showWiringInfo() {
        telemetry.addData("Config name", Mechanisms.LAUNCHER);
        telemetry.addData("Hub", launcher.getController().getConnectionInfo());
        telemetry.addData("Port", launcher.getPortNumber());
        telemetry.addData("Motor type in config", launcher.getMotorType().getName());
        telemetry.addData("Direction", reversed ? "REVERSE" : "FORWARD");
    }
}
