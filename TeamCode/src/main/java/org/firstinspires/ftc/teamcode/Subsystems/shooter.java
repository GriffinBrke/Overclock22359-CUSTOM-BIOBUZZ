package org.firstinspires.ftc.teamcode.Subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.GlobalVars.VelConstA;
import static org.firstinspires.ftc.teamcode.GlobalVars.VelConstB;
import static org.firstinspires.ftc.teamcode.GlobalVars.VelConstC;

import com.arcrobotics.ftclib.controller.PIDFController;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Robot;

public class shooter {
    private DcMotorEx shooter;
    private PIDFController controller = new PIDFController(0.00065, 0, 0.000123, 0.544);
    public static Robot.Mode shooterMode = Robot.Mode.OFF;
    public static double targetVelocity;

    public shooter(HardwareMap hardwareMap)
    {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        shooter.setDirection(DcMotorEx.Direction.REVERSE);
    }

    public Command periodic(double distance)
    {
        calulateTargetVelocity(distance);
        return infinite(() ->
        {
            switch (shooterMode) {
                case ON:
                    shooter.setPower(controller.calculate(shooter.getVelocity(), targetVelocity));
                    break;
                case OFF:
                    shooter.setPower(0);
                    break;
            }
        });
    }

    public Command turnOn()
    {
        return instant(
                () -> shooterMode = Robot.Mode.ON
        );
    }

    public Command turnOff()
    {
        return instant(
                () -> shooterMode = Robot.Mode.OFF
        );
    }

    public void calulateTargetVelocity(double distance)
    {
        targetVelocity = VelConstA*distance*distance + VelConstB*distance + VelConstC;
    }

    //for tuning shooter
    public void runToVelocity(double goal)
    {
        shooter.setPower(controller.calculate(shooter.getVelocity(), goal));
    }

    public double getVelocity()
    {
        return shooter.getVelocity();
    }

    public double getTargetVelocity()
    {
        return targetVelocity;
    }
}