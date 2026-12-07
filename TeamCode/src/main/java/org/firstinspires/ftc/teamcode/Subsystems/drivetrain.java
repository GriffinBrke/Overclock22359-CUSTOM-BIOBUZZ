package org.firstinspires.ftc.teamcode.Subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import static org.firstinspires.ftc.teamcode.GlobalVars.phase;
import static org.firstinspires.ftc.teamcode.Subsystems.shooter.shooterMode;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.GlobalVars;
import org.firstinspires.ftc.teamcode.Robot;

import java.util.Objects;

public class drivetrain {
    private DcMotorEx leftFront, rightFront, rightBack, leftBack;
    private double slowMultiplier = 0.6;

    public drivetrain(HardwareMap hardwareMap)
    {
        leftFront = hardwareMap.get(DcMotorEx.class,"leftFront");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");
        leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");

        //changed direction for all to see if it can match auton
        leftFront.setDirection(DcMotorEx.Direction.FORWARD);
        rightFront.setDirection(DcMotorEx.Direction.REVERSE);
        rightBack.setDirection(DcMotorEx.Direction.REVERSE);
        leftBack.setDirection(DcMotorEx.Direction.FORWARD);

        leftFront.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        leftBack.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        leftFront.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
    }

    public Command periodic(GamepadEx gamepad, Follower follower)
    {
        return infinite(() ->
        {
            if (Objects.requireNonNull(phase) == GlobalVars.Phase.TELEOP) {
////                maybe change this so we can do gradual power
//                if (shooterMode == Robot.Mode.ON)
//                {
//                    follower.manual(
//                            -gamepad.getLeftY() * slowMultiplier,
//                            gamepad.getLeftX() * slowMultiplier,
//                            gamepad.getRightX() * slowMultiplier
//                    );
//                }
//                else
//                {
//                    follower.manual(
//                            -gamepad.getLeftY(),
//                            gamepad.getLeftX(),
//                            gamepad.getRightX()
//                    );
//                }
//                follower.update();
//                follower.manual(ManualDrive.fieldCentric(
//                        -gamepad.getLeftY(),
//                        gamepad.getLeftX(),
//                        gamepad.getRightX(),
//                        follower.pose().heading()));
                double y = -gamepad.getLeftY();
                double x = gamepad.getLeftX() * 1.1;
                double rx = gamepad.getRightX();

                double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

                double frontLeftPower = (y - x - rx)/ denominator;
                double backLeftPower = (y + x - rx)/ denominator;
                double frontRightPower = (y + x + rx) / denominator;
                double backRightPower = (y - x + rx)/ denominator;

                leftFront.setPower(-frontLeftPower);
                leftBack.setPower(-backLeftPower);
                rightFront.setPower(-frontRightPower);
                rightBack.setPower(-backRightPower);
            }
        });
    }
}