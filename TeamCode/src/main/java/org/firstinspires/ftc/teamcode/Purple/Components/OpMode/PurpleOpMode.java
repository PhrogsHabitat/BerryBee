package org.firstinspires.ftc.teamcode.Purple.Components.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.skeletonarmy.marrow.TimerEx;

import java.util.concurrent.TimeUnit;

public abstract class PurpleOpMode extends LinearOpMode
{
	/** Match countdown: 150 seconds for TeleOp, 30 seconds for Autonomous. */
	public final TimerEx MatchTime = new TimerEx(getMatchDurationSeconds(), TimeUnit.SECONDS);

	private double getMatchDurationSeconds()
	{
		if (getClass().isAnnotationPresent(Autonomous.class)) return 30.0;
		if (getClass().isAnnotationPresent(TeleOp.class)) return 150.0;
		return 150.0;
	}

    @Override
    public void runOpMode()
    {
		MatchTime.restart();
        create();
        waitForStart();

        while (opModeIsActive())
        {
            update();
        }

        destroy();
    }

    public abstract void create();

    public abstract void update();

    public abstract void destroy();
}


