package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.hardware.AbsoluteAnalogEncoder;
import com.seattlesolvers.solverslib.hardware.motors.CRServoEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "turret encoder Tester")
public class ForwardTurretTester extends OpMode {
    private CRServoEx turret;
    private PIDController controller = new PIDController(0.018, 0.000, 0.0003, 0);
    private AbsoluteAnalogEncoder absoluteAnalogEncoder;

    @Override
    public void init() {
        absoluteAnalogEncoder = new AbsoluteAnalogEncoder(hardwareMap, "turretEncoder", 3.3, AngleUnit.DEGREES);
//        absoluteAnalogEncoder.zero(Math.toRadians(rawForward - 180));

        turret = new CRServoEx(hardwareMap, "turret", absoluteAnalogEncoder, CRServoEx.RunMode.RawPower);
    }

    @Override
    public void loop() {
        telemetry.addData("angle", absoluteAnalogEncoder.getCurrentPosition());
    }
}
