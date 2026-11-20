package org.firstinspires.ftc.teamcode.Purple.Tools;

import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.controllers.Controller;
import com.pedropathing.controllers.PIDController;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Purple.Controls;
import org.firstinspires.ftc.teamcode.Purple.Names;

import java.util.Locale;

@Configurable
@TeleOp(name = "Motor Tuner", group = "Utility")
public class MotorTuner extends OpMode
{
	// Tested Explosher motor parameters
	private static final String MOTOR_NAME = Names.EXPLOSHER2;
	private static final double CPR = 112.0;
	private static final double MAX_RPM = 6000.0;

	private static final double RPM_STEP_FINE = 10.0;
	private static final double RPM_STEP_COARSE = 100.0;
	private static final double DEFAULT_EXPLOSHER_TARGET_RPM = 2900.0;

	// Adjustable PID gains & Feedforward for velocity control
	public static double kP = 0.01;
	public static double kI = 0.0;
	public static double kD = 0.00005;
	public static double kF = 0.001 / MAX_RPM;

	private MotorEx motor;
	private Controls controls;
	private PIDController pidController;
	private double targetRPM = 0.0;

	// Tuning selection via gamepad
	private int activeGainIndex = 0; // 0: kP, 1: kI, 2: kD, 3: kF
	private static final String[] GAIN_NAMES = {"kP", "kI", "kD", "kF"};

	@Override
	public void init ()
	{
		// Set up motor using FTCLib MotorEx class in raw power mode for custom PID control
		motor = new MotorEx(hardwareMap, MOTOR_NAME, CPR, MAX_RPM);
		motor.setRunMode(Motor.RunMode.RawPower);
		motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
		motor.resetEncoder();

		// Instantiate PedroPathing custom PID controller
		pidController = Controller.pid(kP, kI, kD);

		controls = new Controls(gamepad1);

		telemetry.addData("Status", "Initialized MotorTuner for " + MOTOR_NAME);
		telemetry.update();
	}

	@Override
	public void loop ()
	{
		controls.update();

		// Sync PID gains with live static values (from Panels/Dashboard or gamepad tuning)
		pidController.kP = kP;
		pidController.kI = kI;
		pidController.kD = kD;

		// Gamepad controls to adjust target velocity
		if (controls.justPressed("dpad_up"))
		{
			targetRPM += RPM_STEP_FINE;
		}
		else if (controls.justPressed("dpad_down"))
		{
			targetRPM -= RPM_STEP_FINE;
		}
		else if (controls.justPressed("dpad_right") || controls.justPressed("right_bumper"))
		{
			targetRPM += RPM_STEP_COARSE;
		}
		else if (controls.justPressed("dpad_left") || controls.justPressed("left_bumper"))
		{
			targetRPM -= RPM_STEP_COARSE;
		}
		else if (controls.justPressed("a"))
		{
			targetRPM = 0.0;
			pidController.reset();
		}
		else if (controls.justPressed("y"))
		{
			targetRPM = DEFAULT_EXPLOSHER_TARGET_RPM;
		}

		// Gamepad controls to cycle and adjust active PID gain
		if (controls.justPressed("x"))
		{
			activeGainIndex = (activeGainIndex + 1) % GAIN_NAMES.length;
		}

		double adjustStep = getAdjustStep(activeGainIndex);
		if (controls.justPressed("right_trigger"))
		{
			adjustGain(activeGainIndex, adjustStep);
		}
		else if (controls.justPressed("left_trigger"))
		{
			adjustGain(activeGainIndex, -adjustStep);
		}

		// Clamp target RPM within limits
		targetRPM = Math.max(-MAX_RPM, Math.min(MAX_RPM, targetRPM));

		// Read current velocity from motor encoder
		double currentTPS = motor.getVelocity();
		double currentRPM = currentTPS * 60.0 / CPR;
		double errorRPM = targetRPM - currentRPM;

		// Calculate PID output via PedroPathing's PIDController and feedforward
		double pidOutput = pidController.calculate(targetRPM, errorRPM);
		double feedforwardOutput = targetRPM * kF;
		double totalPower = feedforwardOutput + pidOutput;

		// Clamp total power to valid motor range [-1.0, 1.0]
		double motorPower = Math.max(-1.0, Math.min(1.0, totalPower));

		if (targetRPM == 0.0 && Math.abs(currentRPM) < 15.0)
		{
			motor.set(0.0);
			pidController.reset();
		}
		else
		{
			motor.set(motorPower);
		}

		// Report telemetry: target vs current velocity, error, PID breakdown, and motor power
		telemetry.addData("Motor Name", MOTOR_NAME);
		telemetry.addData("Target RPM", String.format(Locale.US, "%.1f", targetRPM));
		telemetry.addData("Current RPM", String.format(Locale.US, "%.1f", currentRPM));
		telemetry.addData("Error RPM", String.format(Locale.US, "%.1f", errorRPM));
		telemetry.addLine();
		telemetry.addData("Active Tuning Gain", GAIN_NAMES[activeGainIndex]);
		telemetry.addData("kP", String.format(Locale.US, "%.6f", kP));
		telemetry.addData("kI", String.format(Locale.US, "%.6f", kI));
		telemetry.addData("kD", String.format(Locale.US, "%.6f", kD));
		telemetry.addData("kF", String.format(Locale.US, "%.6f", kF));
		telemetry.addLine();
		telemetry.addData("Feedforward Output", String.format(Locale.US, "%.4f", feedforwardOutput));
		telemetry.addData("PID Output", String.format(Locale.US, "%.4f", pidOutput));
		telemetry.addData("Motor Power", String.format(Locale.US, "%.3f", motorPower));
		telemetry.addData("Encoder Position", motor.getCurrentPosition());

		telemetry.addLine();
		telemetry.addLine("Controls:");
		telemetry.addLine("  DPAD Up/Down: +/- 10 Target RPM");
		telemetry.addLine("  DPAD Left/Right or Bumpers: +/- 100 Target RPM");
		telemetry.addLine("  A Button: Target 0 RPM (Reset PID)");
		telemetry.addLine("  Y Button: Target 2900 RPM");
		telemetry.addLine("  X Button: Cycle active gain (kP -> kI -> kD -> kF)");
		telemetry.addLine("  Triggers (L/R): Adjust selected gain");
		telemetry.update();
	}

	private double getAdjustStep (int gainIndex)
	{
		switch (gainIndex)
		{
			case 0: return 0.00005; // kP step
			case 1: return 0.00001; // kI step
			case 2: return 0.000005; // kD step
			case 3: return 0.00001; // kF step
			default: return 0.0001;
		}
	}

	private void adjustGain (int gainIndex, double delta)
	{
		switch (gainIndex)
		{
			case 0: kP = Math.max(0.0, kP + delta); break;
			case 1: kI = Math.max(0.0, kI + delta); break;
			case 2: kD = Math.max(0.0, kD + delta); break;
			case 3: kF = Math.max(0.0, kF + delta); break;
		}
	}

	@Override
	public void stop ()
	{
		if (motor != null)
		{
			motor.stopMotor();
		}
	}
}
