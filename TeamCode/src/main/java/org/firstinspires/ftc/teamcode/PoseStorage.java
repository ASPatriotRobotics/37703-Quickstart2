package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public class PoseStorage {
    // Defaults to your Auton start pose if TeleOp is run standalone without Auton first
    public static Pose currentPose = PoseFactory.degrees().of(0, 0, 0);

    //Diagnostics:  who save the pose, when, and when this memory was created.
    public static String savedBy = "nobody";
    public static long savedAtMs = 0;
    public static long saveCount = 0;
    public static final long MEMORY_STARTED_MS = System.currentTimeMillis();

    public static long ignoredZeroSaves = 0;

    public static void save(Pose pose, String who){
        // Never save an all-zero pose. When an OpMode is stopped (e.g. the 30 s auton timer),
        // the hardware can read back zeros for one last loop, and saving that would wipe the
        // real pose we just spent the whole auton tracking.
        if (pose == null || (pose.x() == 0 && pose.y() == 0 && pose.heading() == 0)) {
            ignoredZeroSaves++;
            return;
        }
        currentPose = pose;
        savedBy = who;
        savedAtMs = System.currentTimeMillis();
        saveCount++;
    }

    public static String describe(){
        long now = System.currentTimeMillis();
        String memory = String.format("memory started %.0f s ago", (now-MEMORY_STARTED_MS)/1000.0);
        if (savedAtMs == 0) return "NEVER saved (" + memory+ ")";
        return String.format("saved by %s %.0f s ago.  %d saves, %d zero saves ignored (%s)",
                savedBy, (now-savedAtMs)/1000.0, saveCount, ignoredZeroSaves, memory);

    }
}
