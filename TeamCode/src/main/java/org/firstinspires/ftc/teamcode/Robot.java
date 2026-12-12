package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.GlobalVars.BLUE_GOAL_BACK;
import static org.firstinspires.ftc.teamcode.GlobalVars.BLUE_GOAL_FRONT;
import static org.firstinspires.ftc.teamcode.GlobalVars.RED_GOAL_BACK;
import static org.firstinspires.ftc.teamcode.GlobalVars.RED_GOAL_FRONT;
import static org.firstinspires.ftc.teamcode.GlobalVars.alliance;
import static org.firstinspires.ftc.teamcode.GlobalVars.currentGoalPose;
import static org.firstinspires.ftc.teamcode.GlobalVars.partUp;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.GlobalVars;
import org.firstinspires.ftc.teamcode.Subsystems.drivetrain;
import org.firstinspires.ftc.teamcode.Subsystems.flowerRamp;
import org.firstinspires.ftc.teamcode.Subsystems.intake;
import org.firstinspires.ftc.teamcode.Subsystems.midtake;
import org.firstinspires.ftc.teamcode.Subsystems.shooter;
import org.firstinspires.ftc.teamcode.Subsystems.turret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Robot {
    public final intake intake;
    public final midtake midtake;
    public final shooter shooter;
    public final turret turret;
    public final drivetrain drivetrain;
    public final flowerRamp flowerRamp;
    //    public final limelight limelight;
    public final Follower follower;
    public final TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    public static VoltageSensor voltageSensor;
    public Pose startPose;
    public double distance;
    public enum Mode
    {
        ON,
        OFF,
        BACK
    }

    public Robot(HardwareMap hardwareMap)
    {
        intake = new intake(hardwareMap);
        midtake = new midtake(hardwareMap);
        shooter = new shooter(hardwareMap);
        turret = new turret(hardwareMap);
        drivetrain = new drivetrain(hardwareMap);
        flowerRamp = new flowerRamp(hardwareMap);
//        limelight = new limelight(hardwareMap);
        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");

        follower = Constants.create(hardwareMap);
        follower.update();
    }


    /**
     * <pre>Update the following:
     *      -Panels Telemetry
     *      -follower</pre>
     */
    public void update()
    {
        panelsTelemetry.update();
        follower.update();
    }

//    /**
//     * Call this method to manually init the followers starting Pose
//     * @param startPose
//     */
//    public void setStartingPose(Pose startPose)
//    {
//        this.startPose = startPose;
//        follower.setPose(this.startPose);
//        follower.update();
//    }
}