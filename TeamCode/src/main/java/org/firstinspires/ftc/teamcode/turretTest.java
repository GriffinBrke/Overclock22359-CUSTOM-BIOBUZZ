package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.CRTurret;
import org.firstinspires.ftc.teamcode.Subsystems.turret;

@TeleOp(name = "Turret Test")
public class turretTest extends OpMode {
    private TelemetryManager telemetryManager = PanelsTelemetry.INSTANCE.getTelemetry();
    private CRTurret turret;
    @Override
    public void init() {
        turret = new CRTurret(hardwareMap);
        GlobalVars.setBlue();
        GlobalVars.setTeleOp();
        Scheduler.reset();
        Scheduler.schedule(turret.periodic(telemetryManager));
    }

    @Override
    public void loop() {
        Scheduler.execute();
    }
}
