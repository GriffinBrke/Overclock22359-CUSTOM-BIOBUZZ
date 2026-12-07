package org.firstinspires.ftc.teamcode.Subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.GlobalVars;
import org.firstinspires.ftc.teamcode.Robot;

public class intake {
    private DcMotorEx intake;
    public Robot.Mode intakeMode = Robot.Mode.OFF;

    public intake(HardwareMap hardwareMap)
    {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        intake.setDirection(DcMotorEx.Direction.FORWARD);
        intake.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }

    public Command periodic()
    {
        return infinite(() ->
        {
            switch (intakeMode) {
                case ON:
                    GlobalVars.setGradualVoltageCompensatingMotorPower(intake, 0.85, intake.getPower());
                    break;
                case OFF:
                    GlobalVars.setGradualVoltageCompensatingMotorPower(intake, 0, intake.getPower());
                    break;
                case BACK:
                    GlobalVars.setGradualVoltageCompensatingMotorPower(intake, -0.5, intake.getPower());
                    break;
            }
        });
    }

    public void setPower(double power)
    {
        intake.setPower(power);
    }

    public Command turnOn()
    {
        return instant(
                () -> intakeMode = Robot.Mode.ON
        );
    }

    public Command turnOff()
    {
        return instant(
                () -> intakeMode = Robot.Mode.OFF
        );
    }
}