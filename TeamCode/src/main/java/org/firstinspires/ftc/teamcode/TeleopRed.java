package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.GlobalVars.poseFactory;
import static org.firstinspires.ftc.teamcode.Subsystems.shooter.shooterMode;

import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.GlobalVars;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotOpMode;

@TeleOp(name = "TeleOp RED", group = "TeleOp")
public class TeleopRed extends RobotOpMode {
    @Override
    public void init() {
        GlobalVars.setRed();
        super.init();
        GlobalVars.setTeleOp();
    }

    public void intake()
    {
        if (gamepadEx1.wasJustPressed(GamepadKeys.Button.Y))
        {
            super.robot.intake.intakeMode =
                    super.robot.intake.intakeMode == Robot.Mode.ON
                            ? Robot.Mode.OFF
                            : Robot.Mode.ON;
        }
    }

    public void midtake()
    {
        if (gamepadEx1.wasJustPressed(GamepadKeys.Button.B))
        {
            super.robot.midtake.midtakeMode =
                    super.robot.midtake.midtakeMode == Robot.Mode.ON
                            ? Robot.Mode.OFF
                            : Robot.Mode.ON;
        }
    }

    public void shooter()
    {
        if (gamepadEx1.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER))
        {
            shooterMode =
                    shooterMode == Robot.Mode.ON
                            ? Robot.Mode.OFF
                            : Robot.Mode.ON;
        }
    }

    public void flowerRamp()
    {
        if (gamepadEx1.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER))
        {
            super.robot.flowerRamp.flowerPosition =
                    super.robot.flowerRamp.flowerPosition == Robot.Mode.ON
                            ? Robot.Mode.OFF
                            : Robot.Mode.ON;
        }
    }

//    public void resetPose()
//    {
//        if (gamepadEx1.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER))
//        {
//            super.robot.follower.setPose(poseFactory.of(133, 9, 0));
//        }
//    }

    @Override
    public void loop() {
        super.loop();
        intake();
        midtake();
        shooter();
        flowerRamp();
//        resetPose();
    }
}