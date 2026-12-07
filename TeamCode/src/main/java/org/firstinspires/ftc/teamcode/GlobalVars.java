package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.util.MathUtils;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;

import java.util.HashMap;
import java.util.Map;

public class GlobalVars {
    public static final Pose RED_GOAL_FRONT = new Pose(58,86);
    public static final Pose RED_GOAL_BACK = new Pose(58,56);
    public static final Pose BLUE_GOAL_FRONT = new Pose(84,86);
    public static final Pose BLUE_GOAL_BACK = new Pose(84,56);
    public static Pose currentGoalPose;
    public static Pose autoEndPose;
    public static PoseFactory poseFactory;
    public static ElapsedTime timer = new ElapsedTime();
    public static Map<Integer, HivePartUp> fiducialLookUp = new HashMap<>();
    //Order is RedFront, RedBack, BlueBack, BlueFront
    public static final int[][] fiducialIDs = {{30, 31, 32, 33},{34, 35, 36, 37}, {38, 39, 40, 41}, {42, 43, 44, 45}};
    public final static double VelConstA = 0.01,VelConstB = 2,VelConstC = 1200;
    public final static double angleConstA = 0.0001,angleConstB = 0.35,angleConstC = 20;
    public final static double RampRate = 2;
    public static double lastTime = 0;
    public final static double targetVoltage = 12;
    public enum Alliance
    {
        RED,
        BLUE
    }
    public static Alliance alliance;
    public enum Phase
    {
        AUTO,
        TELEOP
    }
    public static Phase phase;
    public enum HivePartUp
    {
        BackUp,
        FrontUp,
    }
    public static HivePartUp partUp;

    public static void setRed()
    {
        timer.reset();
        lastTime = 0;
        alliance = Alliance.RED;
        partUp = HivePartUp.BackUp;
//        poseFactory = PoseFactory.degrees().mirrorY(70.75).mirrorX(70.75); //check this
        currentGoalPose = RED_GOAL_BACK;
        fiducialLookUp.clear();
        for (int id: fiducialIDs[0])
        {
            fiducialLookUp.put(id, HivePartUp.FrontUp);
        }
        for (int id: fiducialIDs[1])
        {
            fiducialLookUp.put(id, HivePartUp.BackUp);
        }
    }
    public static void setBlue()
    {
        timer.reset();
        lastTime = 0;
        alliance = Alliance.BLUE;
        partUp = HivePartUp.FrontUp;
        currentGoalPose = BLUE_GOAL_FRONT;
//        poseFactory = PoseFactory.degrees();
        fiducialLookUp.clear();
        for (int id: fiducialIDs[2])
        {
            fiducialLookUp.put(id, HivePartUp.BackUp);
        }
        for (int id: fiducialIDs[3])
        {
            fiducialLookUp.put(id, HivePartUp.FrontUp);
        }
    }
    public static void setAuto()
    {
        phase = Phase.AUTO;
        timer.reset();
        lastTime = 0;
    }
    public static void setTeleOp()
    {
        phase = Phase.TELEOP;
        timer.reset();
        lastTime = 0;
    }
    //Called a slew-rate limiter and made it voltage compensating, maybe add current limiter
    public static void setGradualVoltageCompensatingMotorPower(DcMotorEx motor, double goalPower, double currentPower)
    {
        double compensationFactor = Range.clip(targetVoltage/ Robot.voltageSensor.getVoltage(), 0, 1);
        double deltaTime = timer.seconds() - lastTime;
        lastTime = timer.seconds();

        double maxChange = RampRate * deltaTime;
        double powerDelta = goalPower - currentPower;

        if (Math.abs(powerDelta) > maxChange)
        {
            currentPower += Math.signum(powerDelta) * maxChange; //Math.signum extracts the sign
        }
        else
        {
            currentPower = goalPower;
        }
        motor.setPower(MathUtils.clamp(currentPower*compensationFactor, -1, 1));
        motor.setPower(goalPower);
    }
}