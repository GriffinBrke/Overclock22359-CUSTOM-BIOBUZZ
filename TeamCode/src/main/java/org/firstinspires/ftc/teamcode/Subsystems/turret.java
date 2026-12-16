package org.firstinspires.ftc.teamcode.Subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import static org.firstinspires.ftc.teamcode.GlobalVars.alliance;
import static org.firstinspires.ftc.teamcode.GlobalVars.currentGoalPose;
import static org.firstinspires.ftc.teamcode.GlobalVars.fiducialLookUp;
import static org.firstinspires.ftc.teamcode.GlobalVars.partUp;

import com.arcrobotics.ftclib.hardware.ServoEx;
import com.arcrobotics.ftclib.hardware.SimpleServo;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Command;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.GlobalVars;

import java.util.List;

public class turret {
    private Limelight3A limelight;
    private ServoEx turret;
    private final double deadband = 1.5;//degrees
    private double tx;

    public turret(HardwareMap hardwareMap)
    {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(20);
        limelight.start();

        turret = new SimpleServo(hardwareMap, "turret", -160, 160, AngleUnit.DEGREES);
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
            telemetryManager.debug("Alliance Color: ", alliance);
            telemetryManager.debug("Part Up: ", partUp);
            telemetryManager.debug("Current Goal Pose: ", currentGoalPose);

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
                        if (Math.abs(tx) > deadband)
                        {
                            turn();
                            telemetryManager.debug("turning");
                        }
                    }
                }
            }
        });
    }

    public void turnOff()
    {
        limelight.stop();
    }

    public void turn()
    {
        double targetAngle = turret.getAngle(AngleUnit.DEGREES) + tx;

        if (targetAngle > 160)
        {
            targetAngle = -160;
        }
        else if (targetAngle < -160)
        {
            targetAngle = 160;
        }

        turret.turnToAngle(targetAngle, AngleUnit.DEGREES);
//        turret.rotateByAngle(tx, AngleUnit.DEGREES);
    }
}
