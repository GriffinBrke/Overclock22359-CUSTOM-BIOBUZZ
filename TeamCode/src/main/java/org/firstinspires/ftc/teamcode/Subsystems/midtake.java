package org.firstinspires.ftc.teamcode.Subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.GlobalVars;
import org.firstinspires.ftc.teamcode.Robot;

public class midtake {
    private DcMotorEx midtake;
    public Robot.Mode midtakeMode = Robot.Mode.OFF;

    public midtake(HardwareMap hardwareMap)
    {
        midtake = hardwareMap.get(DcMotorEx.class, "midtake");
        midtake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        midtake.setDirection(DcMotorEx.Direction.FORWARD);
        midtake.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }

    public Command periodic()
    {
        return infinite(() ->
        {
            switch (midtakeMode) {
                case ON:
                    GlobalVars.setGradualVoltageCompensatingMotorPower(midtake, 0.9, midtake.getPower());
                    break;
                case OFF:
                    GlobalVars.setGradualVoltageCompensatingMotorPower(midtake, 0, midtake.getPower());
                    break;
                case BACK:
                    GlobalVars.setGradualVoltageCompensatingMotorPower(midtake, -0.9, midtake.getPower());
                    break;
            }
        });
    }

    public void setPower(double power)
    {
        midtake.setPower(power);
    }

    public Command turnOn()
    {
        return instant(
                () -> midtakeMode = Robot.Mode.ON
        );
    }

    public Command turnOff()
    {
        return instant(
                () -> midtakeMode = Robot.Mode.OFF
        );
    }
}