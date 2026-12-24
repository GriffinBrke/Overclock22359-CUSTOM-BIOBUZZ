package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@Configurable
public class PIDController {
    private TelemetryManager telemetryManager = PanelsTelemetry.INSTANCE.getTelemetry();
    private double Kp, Ki, Kd, Kf;
    public double goalG = 0;
    public double error = 0;
    public double lowPassAlpha = 0.5;//how much it reacts to new values

    private double integralSum;
    private double lastError;
    private double output;

    private ElapsedTime timer = new ElapsedTime();
    private double lastFilteredDerivative = 0;

    public PIDController() {
        this.Kp = 0.0;
        this.Ki = 0.0;
        this.Kd = 0.0;
        timer.reset();
    }

    public PIDController(double Kp, double Ki, double Kd, double Kf) {
        this.Kp = Kp;
        this.Ki = Ki;
        this.Kd = Kd;
        this.Kf = Kf;

        this.integralSum = 0.0;
        this.lastError = 0.0;
        timer.reset();
    }

    public void updateConstants(double Kp, double Ki, double Kd, double Kf) {
        this.Kp = Kp;
        this.Ki = Ki;
        this.Kd = Kd;
        this.Kf = Kf;
    }

    public double getKp() {
        return Kp;
    }

    public double getKi() {
        return Ki;
    }

    public double getKd() {
        return Kd;
    }

    public double getKf() {
        return Kd;
    }

    public double getState()
    {
        return goalG;
    }

    public double getOutput()
    {
        return output;
    }

    public double calculate(double goal, double state)
    {
        error = goal - Math.abs(state);
        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0) dt = 0.001;

        double pOut = Kp * error;
        integralSum = integralSum + (error * dt);
        double iOut = Range.clip(Ki * integralSum, -1, 1);

        double rawDerivative = (error - lastError) / dt;
        double filteredDerivative = (lowPassAlpha * rawDerivative) + ((1 - lowPassAlpha) * lastFilteredDerivative);
        double dOut = Kd * filteredDerivative;

        double ff = (state > 0) ? Kf : 0;

        lastError = error;
        lastFilteredDerivative = filteredDerivative;

        goalG = goal;
        output = pOut + iOut + dOut + ff;
        //get the final output and apply that power to the motor and ensure it is a valid number
        return Range.clip(pOut + iOut + dOut + ff, -1, 1); //+ff
    }
}