package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public class PoseStorage {
    // Defaults to your Auton start pose if TeleOp is run standalone without Auton first
    public static Pose currentPose = PoseFactory.degrees().of(56, 8, 90);
}
