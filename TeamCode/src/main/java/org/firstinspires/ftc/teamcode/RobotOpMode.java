package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.GlobalVars.autoEndPose;
import static org.firstinspires.ftc.teamcode.GlobalVars.phase;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.GlobalVars;
import org.firstinspires.ftc.teamcode.Robot;

public abstract class RobotOpMode extends OpMode {
    public Robot robot;
    public GamepadEx gamepadEx1 = new GamepadEx(gamepad1);
//    public GamepadEx gamepadEx2 = new GamepadEx(gamepad2);

    /**
     * <pre>inits the parts of the robot:
     *  -Inits the follower and each subsystem
     *  -If teleop, sets the start pose if there is an end auton pose and otherwise sets it to the one manually set
     *  -If teleop, Schedules drivetrain periodic</pre>
     */
    @Override
    public void init() {
        Scheduler.reset();
        robot = new Robot(hardwareMap);
        robot.follower.update();

        Scheduler.schedule(
                robot.shooter.periodic(robot.distance),
                robot.intake.periodic(),
                robot.midtake.periodic(),
                robot.turret.periodic(robot.panelsTelemetry),
                robot.flowerRamp.periodic()
//                robot.limelight.periodic(robot.panelsTelemetry)
        );
        if (phase == GlobalVars.Phase.TELEOP)
        {
            //Must check if its teleop since auton has to manually set their own pose
            Scheduler.schedule(
                    robot.drivetrain.periodic(gamepadEx1, robot.follower)//next param should be robot.follower
            );
        }
    }

    /**
     * <pre>Update the follower, telemetry, and distance the bot is from the current goal
     *      Loops Scheduler.execute() too</pre>
     */
    @Override
    public void loop() {
        robot.update();
        Scheduler.execute();
    }

    /**
     * Saves the ending autoPose in GlobalVars
     */
    @Override
    public void stop() {
//        if (phase == GlobalVars.Phase.AUTO)
//        {
//            GlobalVars.autoEndPose = robot.follower.pose();
//        }
    }
}