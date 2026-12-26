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
import com.seattlesolvers.solverslib.hardware.motors.CRServoGroup;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.GlobalVars;

import java.util.List;

@Configurable
public class CRTurret {
    private CRServoGroup turretGroup;
    private Limelight3A limelight;
//    private CRServo turret;
    private CRServoEx turret1, turret2;
    private AbsoluteAnalogEncoder absoluteAnalogEncoder1, absoluteAnalogEncoder2;
    private PIDController controller = new PIDController(0.018, 0.000, 0.0003);
    private final double deadband = 1;//degrees
    private double tx;
    private double currentAngle1, currentAngle2;
    private double raw1, raw2;
    private double totalDelta1 = 0, totalDelta2 = 0;
    private double lastRaw1, lastRaw2;
    private double gearRatio = 5; //find this

    public CRTurret(HardwareMap hardwareMap)
    {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(alliance == GlobalVars.Alliance.RED ? 1 : 0);
        limelight.setPollRateHz(20);
        limelight.start();
        
        absoluteAnalogEncoder1 = new AbsoluteAnalogEncoder(hardwareMap, "turretEncoder1", 3.3, AngleUnit.DEGREES);
        turret1 = new CRServoEx(hardwareMap, "turret1", absoluteAnalogEncoder1, CRServoEx.RunMode.RawPower);

        absoluteAnalogEncoder2 = new AbsoluteAnalogEncoder(hardwareMap, "turretEncoder2", 3.3, AngleUnit.DEGREES);
        turret2 = new CRServoEx(hardwareMap, "turret2", absoluteAnalogEncoder2, CRServoEx.RunMode.RawPower);

        lastRaw1 = absoluteAnalogEncoder1.getCurrentPosition();
        lastRaw2 = absoluteAnalogEncoder2.getCurrentPosition();

        turretGroup = new CRServoGroup(turret1, turret2);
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

            raw1 = absoluteAnalogEncoder1.getCurrentPosition();
            raw2 = absoluteAnalogEncoder2.getCurrentPosition();

            totalDelta1 += AngleUnit.normalizeDegrees(raw1 - lastRaw1); //encoder jumps form 0 to 360 so normalize ensure it remains reasonable
            totalDelta2 += AngleUnit.normalizeDegrees(raw2 - lastRaw2);

            lastRaw1 = raw1;
            lastRaw2 = raw2;

            currentAngle1 = 180 + (totalDelta1/gearRatio);
            currentAngle2 = 180 + (totalDelta2/gearRatio);

            telemetryManager.debug("Turret Angle 1", "%.1f", currentAngle1);
            telemetryManager.debug("Turret Angle 2", "%.1f", currentAngle2);

            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid())
            {
                tx = result.getTx();
                telemetryManager.debug("tx: ", tx);
                List<LLResultTypes.FiducialResult> fiducialResults = result.getFiducialResults();
                for (LLResultTypes.FiducialResult fr : fiducialResults)
                {
                    //may not work with several ids or face down ones
                    if (Math.abs(currentAngle1 - currentAngle2) > 1.5)
                    {
                        telemetryManager.debug("Axons are too far apart");
                    }

                    GlobalVars.partUp = fiducialLookUp.get(fr.getFiducialId()) != null ? fiducialLookUp.get(fr.getFiducialId()) : partUp;
                    if (fiducialLookUp.get(fr.getFiducialId()) != null)
                    {
                        double power = controller.calculate(0, -tx);
                        if (Math.abs(tx) > deadband && ((currentAngle1 >= 20 && power < 0) || (currentAngle1 <= 340 && power > 0)))
                        {
                            turretGroup.set(power);
//                            turret.setPower(controller.calculate(0, -tx));
                            telemetryManager.debug("turning");
                        }
                        else
                        {
                            turretGroup.set(0);
                        }
                    }
                    else
                    {
                        turretGroup.set(0);
                        telemetryManager.debug("stopped");
                    }
                }
            }
            else
            {
                turretGroup.set(0);
            }
        });
    }

    public void turnOff()
    {
        limelight.stop();
    }
}
