package org.firstinspires.ftc.teamcode.Subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import static org.firstinspires.ftc.teamcode.GlobalVars.alliance;
import static org.firstinspires.ftc.teamcode.GlobalVars.currentGoalPose;
import static org.firstinspires.ftc.teamcode.GlobalVars.fiducialLookUp;
import static org.firstinspires.ftc.teamcode.GlobalVars.partUp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.ivy.Command;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.seattlesolvers.solverslib.hardware.AbsoluteAnalogEncoder;
import com.seattlesolvers.solverslib.hardware.motors.CRServoEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.GlobalVars;

import java.util.List;

@Configurable
public class CRTurret {
    private Limelight3A limelight;
//    private CRServo turret;
    private CRServoEx turret;
//    private PIDController controller = new PIDController(0.018, 0.0003, 0.0003);
    private final double deadband = 1;//degrees
    private double tx;
    private double currentAngle = 0;

    public CRTurret(HardwareMap hardwareMap)
    {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(alliance == GlobalVars.Alliance.RED ? 1 : 0);
        limelight.setPollRateHz(20);
        limelight.start();

        double rawForward = 0;
        turret = new CRServoEx(hardwareMap, "turret", new AbsoluteAnalogEncoder(hardwareMap, "turretEncoder", 3.3, AngleUnit.DEGREES).zero(rawForward - 180), CRServoEx.RunMode.OptimizedPositionalControl);
        turret.setPIDF(new PIDFCoefficients(0.018, 0.0003, 0.0003, 0));
//        turret = hardwareMap.get(CRServo.class, "turret");
//        turret = hardwareMap.get(ServoEx.class, "turret");
        //use CR prob
    }

    public Command periodic(TelemetryManager telemetryManager)
    {
        return infinite(() -> {
            LLStatus status = limelight.getStatus();
            telemetryManager.debug("Name", "%s",
                    status.getName());
            telemetryManager.debug("LL", "Temp: %.1fC, CPU: %.1f%%, FPS: %d",
                    status.getTemp(), status.getCpu(),(int)status.getFps());
            telemetryManager.debug("Pipeline", "Index: %d, Type: %s",
                    status.getPipelineIndex(), status.getPipelineType());
//            telemetryManager.debug("Alliance Color: ", alliance);
//            telemetryManager.debug("Part Up: ", partUp);
//            telemetryManager.debug("Current Goal Pose: ", currentGoalPose);

            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid())
            {
                tx = result.getTx();
                telemetryManager.debug("tx: ", tx);
                List<LLResultTypes.FiducialResult> fiducialResults = result.getFiducialResults();
                for (LLResultTypes.FiducialResult fr : fiducialResults)
                {
                    //may not work with several ids or face down ones
                    GlobalVars.partUp = fiducialLookUp.get(fr.getFiducialId()) != null ? fiducialLookUp.get(fr.getFiducialId()) : partUp;
                    if (fiducialLookUp.get(fr.getFiducialId()) != null)
                    {
                        currentAngle = turret.getAbsoluteEncoder().getCurrentPosition();
                        if (Math.abs(tx) > deadband && Math.abs(currentAngle) < 160)
                        {
                            turret.set(currentAngle + tx);
//                            turret.setPower(controller.calculate(0, -tx));
                            telemetryManager.debug("turning");
                        }
                    }
                    else
                    {
                        turret.set(currentAngle);
                        telemetryManager.debug("stopped");
                    }
                }
            }
            else
            {
                turret.set(currentAngle);
            }
        });
    }

    public void turnOff()
    {
        limelight.stop();
    }

    public void turn()
    {
//        double targetAngle = controller.;

//        if (targetAngle > 160)
//        {
//            targetAngle = -160;
//        }
//        else if (targetAngle < -160)
//        {
//            targetAngle = 160;
//        }
//        if (Math.abs(tx) > deadband)
//        {
//            turret.setPower(controller.calculate(0, -tx));
//        }
//        else
//        {
//            turret.setPower(0);
//        }

//        turret.turnToAngle(targetAngle, AngleUnit.DEGREES);
//        turret.rotateByAngle(tx, AngleUnit.DEGREES);
    }
}
