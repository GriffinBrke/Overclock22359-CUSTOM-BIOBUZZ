package org.firstinspires.ftc.teamcode.Subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.arcrobotics.ftclib.hardware.ServoEx;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot;

public class flowerRamp {
    private ServoEx leftRamp, rightRamp;
    public Robot.Mode flowerPosition = Robot.Mode.OFF;

    public flowerRamp(HardwareMap hardwareMap)
    {
        leftRamp = new SimpleServo(hardwareMap, "leftRamp", 0, 120);
        rightRamp = new SimpleServo(hardwareMap, "rightRamp", 0, -120);
    }

    public Command periodic()
    {
        return infinite(() -> {
            switch (flowerPosition)
            {
                case ON:
                    leftRamp.turnToAngle(120, AngleUnit.DEGREES);
                    rightRamp.turnToAngle(-120, AngleUnit.DEGREES);
                    break;
                case OFF:
                    leftRamp.turnToAngle(0, AngleUnit.DEGREES);
                    rightRamp.turnToAngle(0, AngleUnit.DEGREES);
                    break;
            }
        });
    }

    public Command up()
    {
        return instant(() -> {
            leftRamp.turnToAngle(0, AngleUnit.DEGREES);
            rightRamp.turnToAngle(0, AngleUnit.DEGREES);
        });
    }

    public Command down()
    {
        return instant(() -> {
            leftRamp.turnToAngle(120, AngleUnit.DEGREES);
            rightRamp.turnToAngle(-120, AngleUnit.DEGREES);
        });
    }
}
