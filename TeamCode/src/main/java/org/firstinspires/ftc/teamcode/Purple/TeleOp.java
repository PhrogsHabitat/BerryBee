package org.firstinspires.ftc.teamcode.Purple;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Purple.Components.Drive.PurpleDrive;
import org.firstinspires.ftc.teamcode.Purple.Components.Explosher.Explosher;
import org.firstinspires.ftc.teamcode.Purple.Components.OpMode.PurpleOpMode;
import org.firstinspires.ftc.teamcode.Purple.Components.Vaccum.Vaccum;
import org.firstinspires.ftc.teamcode.Purple.Memory.PurpleMemory;
import org.firstinspires.ftc.teamcode.Purple.Utils.DebugUtil;
import org.firstinspires.ftc.teamcode.Purple.Utils.MathUtil;

import java.util.Locale;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "PurpleTeleOp", group = "Purple")
@Configurable
public class TeleOp extends PurpleOpMode
{
	public static double DEBUG_RPM_STEP = 100.0;
	public static double DEBUG_FINGER_STEP = 0.02;

	public double swagRPM = 2900;
	public double swagRPM2 = 3100;
	public double debugBlockerPos = 0.5;
	public double debugFlickerPos = 0.5;

	private static final Pose ZERO_ORIGIN = new Pose(10, 132, Math.toRadians(270));
	private static final Pose DEFAULT_START = new Pose(14,  90, Math.toRadians(180));
	private Controls driver1;
	private Controls driver2;

	private PurpleDrive drive;
	private Vaccum vaccum;
	private Explosher explosher;

	// Explosher spin-up
	private final ElapsedTime explosherSpinupTimer = new ElapsedTime();
	private boolean wasExplosherSpinning = false;
	private boolean wasDriver2StickUp    = false;
	private boolean wasDriver2StickDown  = false;

	// Edge detection
	private boolean prevSnapArrived = false;
	private boolean wasZeroCombo    = false;

	// Persisted pose (telemetry only)
	private Pose prevPose;

	// Panels
	private static final FieldManager panelsField = PanelsField.INSTANCE.getField();
	private final TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
	private static final Style robotStyle = new Style("", "#3F51B5", 2.0);
	private static final double ROBOT_RADIUS = 9.0;

	@Override
	public void create()
	{
		driver1 = new Controls(gamepad1);
		driver2 = new Controls(gamepad2);

		vaccum = new Vaccum(hardwareMap);
		drive  = new PurpleDrive(hardwareMap, vaccum);
		PurpleDrive.setAvoidance(true);

		// Load previous pose for telemetry, but match original behavior
		// (always start at DEFAULT_START, ignore restored pose).
		try
		{
			prevPose = new Pose(
					Double.parseDouble(PurpleMemory.Instance.persist().get("PrevX", "0")),
					Double.parseDouble(PurpleMemory.Instance.persist().get("PrevY", "0")),
					Math.toRadians(Double.parseDouble(PurpleMemory.Instance.persist().get("PrevHeading", "0")))
			);
		}
		catch (Exception e)
		{
			DebugUtil.logAdd(e.getMessage());
			prevPose = DEFAULT_START;
		}
		drive.setPose(DEFAULT_START);

		explosher = new Explosher(hardwareMap);

		if (Constants.DEBUG_MODE)
		{
			debugBlockerPos = explosher.getPosition(Explosher.BLOCKER);
			debugFlickerPos = explosher.getPosition(Explosher.FLICKER);
		}

		DebugUtil.setTelemetry(telemetry);
	}

	@Override
	public void update()
	{
		driver1.update();
		driver2.update();
		PurpleMemory.Instance.update();

		explosher.update();

		updateDrive();
		drive.update();

		// Rising-edge snap-arrival vibration (was in original updateDrive)
		boolean arrivedNow = drive.isSnapActive() && drive.wasSnapArrived();
		if (arrivedNow && !prevSnapArrived)
		{
			driver1.vibrate(500);
		}
		prevSnapArrived = arrivedNow;

		updateVaccum();
		updateExplosher();

		updateTelemetry();
		updatePanelsTelemetry();
		DebugUtil.update();
	}

	@Override
	public void destroy()
	{
		drive.savePose();
		drive.destroy();
		if (explosher != null) explosher.stop();
	}

	private void updateDrive()
	{
		if (drive.isFallback())
		{
			drive.setInputs(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
			return;
		}

		boolean leftBumperDown = driver1.isPressed("left_bumper");
		boolean rightBumperDown = driver1.isPressed("right_bumper");

		boolean fallbackCombo = driver1.isPressed("y") && driver1.isPressed("start") && rightBumperDown;
		boolean zeroCombo = driver1.isPressed("y") && driver1.isPressed("start") && !rightBumperDown;

		if (fallbackCombo)
		{
			drive.setFallback(true);
			return;
		}

		if (zeroCombo)
		{
			if (!wasZeroCombo)
			{
				drive.zeroAt(ZERO_ORIGIN);
			}
			wasZeroCombo = true;
			return;
		}
		if (wasZeroCombo)
		{
			wasZeroCombo = false;
			drive.manual();

			// Small nudge to drop any latched hold target. Equivalent to the
			// original ManualDrive.driveOrHold(follower, 0.05, 0.05, 0.05).
			// (Scaled up so it survives DRIVE_POWER_SCALE deadbanding.)
			drive.setInputs(0.1, 0.1, 0.1);
			return;
		}

		if (!drive.isSnapActive())
		{
			if (driver1.justPressed("left_bumper"))
			{
				drive.snapNearest(PurpleDrive.SnapType.POLLEN);
			}
			else if (driver1.justPressed("right_bumper"))
			{
				drive.snapNearest(PurpleDrive.SnapType.NECTAR);
			}
		}

		if (drive.isSnapActive())
		{
			boolean holding = (drive.activeSnapType() == PurpleDrive.SnapType.POLLEN) ? leftBumperDown : rightBumperDown;

			if (!holding)
			{
				drive.cancelSnap();
			}
			else
			{
				return; // holding the relevant bumper stay snapped
			}
		}

		drive.setInputs(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
	}

	private void updateVaccum()
	{
		if (driver2.isPressed("y"))
		{
			vaccum.setPower(0.6);
		}
		else if (driver2.isPressed("x"))
		{
			vaccum.setPower(-0.35);
		}
		else
		{
			vaccum.setPower(0.0);
		}
	}

	private void updateExplosher()
	{
		explosher.setRegressionEnabled(false);

		if (Constants.DEBUG_MODE)
		{
			updateExplosherDebug();
			return;
		}

		double rightStickY = driver2.getRightStickY();
		boolean stickUp = rightStickY >  0.5;
		boolean stickDown = rightStickY < -0.5;

		if (stickUp && !wasDriver2StickUp)
		{
			driver2.vibrate(250);
			explosher.setRPM(Explosher.TARGET_RPM);
		}
		else if (stickDown && !wasDriver2StickDown)
		{
			driver2.vibrate(250);
			explosher.setRPM(-Explosher.TARGET_RPM);
		}
		else if (!stickUp && !stickDown)
		{
			explosher.setRPM(0);
		}
		else
		{
			explosher.setRPM(stickUp ? Explosher.TARGET_RPM : -Explosher.TARGET_RPM);
		}

		wasDriver2StickUp = stickUp;
		wasDriver2StickDown = stickDown;

		boolean isSpinning = Math.abs(explosher.getTargetRPM()) > 10.0;
		if (isSpinning)
		{
			if (!wasExplosherSpinning)
			{
				explosherSpinupTimer.reset();
				wasExplosherSpinning = true;
			}
		}
		else
		{
			wasExplosherSpinning = false;
			explosherSpinupTimer.reset();
		}
		boolean explosherReady = wasExplosherSpinning && (explosherSpinupTimer.seconds() >= 2.0);

		boolean rightTriggerPressed = driver2.isPressed("right_trigger");
		if (driver2.justPressed("right_trigger"))
		{
			driver2.vibrate(10);
		}

		boolean snapArrived  = drive.isSnapActive() && drive.wasSnapArrived();
		boolean isPollenSnap = drive.activeSnapType() == PurpleDrive.SnapType.POLLEN;

		boolean blockerStop;
		boolean flickerStop;

		if (!drive.isFallback())
		{
			blockerStop = rightTriggerPressed && explosherReady && snapArrived &&  isPollenSnap;
			flickerStop = rightTriggerPressed && explosherReady && snapArrived && !isPollenSnap;
		}
		else
		{
			blockerStop = driver2.isPressed("left_bumper");
			flickerStop = driver2.isPressed("right_bumper");
		}

		boolean forceOut = driver2.isPressed("left_trigger");

		explosher.setGateState(Explosher.BLOCKER, forceOut ? Explosher.GateState.STOP : blockerStop ? Explosher.GateState.STOP : Explosher.GateState.PASS);
		explosher.setGateState(Explosher.FLICKER, forceOut ? Explosher.GateState.STOP : flickerStop ? Explosher.GateState.STOP : Explosher.GateState.PASS);
	}

	private void updateExplosherDebug()
	{
		if (driver1.justPressed("dpad_up"))    swagRPM  += DEBUG_RPM_STEP;
		if (driver1.justPressed("dpad_down"))  swagRPM  -= DEBUG_RPM_STEP;
		if (driver1.justPressed("dpad_right")) swagRPM2 += DEBUG_RPM_STEP;
		if (driver1.justPressed("dpad_left"))  swagRPM2 -= DEBUG_RPM_STEP;

		swagRPM  = MathUtil.clamp(swagRPM,  0.0, explosher.getMaxRPM());
		swagRPM2 = MathUtil.clamp(swagRPM2, 0.0, explosher.getMaxRPM());

		explosher.setRPM(1, swagRPM);
		explosher.setRPM(2, swagRPM2);

		if (driver2.justPressed("dpad_up"))    debugBlockerPos += DEBUG_FINGER_STEP;
		if (driver2.justPressed("dpad_down"))  debugBlockerPos -= DEBUG_FINGER_STEP;
		if (driver2.justPressed("dpad_right")) debugFlickerPos += DEBUG_FINGER_STEP;
		if (driver2.justPressed("dpad_left"))  debugFlickerPos -= DEBUG_FINGER_STEP;

		debugBlockerPos = MathUtil.clamp(debugBlockerPos, 0.0, 1.0);
		debugFlickerPos = MathUtil.clamp(debugFlickerPos, 0.0, 1.0);

		explosher.setPosition(Explosher.BLOCKER, debugBlockerPos);
		explosher.setPosition(Explosher.FLICKER, debugFlickerPos);
	}

	private void updateTelemetry()
	{
		Pose pose = drive.pose();

		try
		{
			DebugUtil.logAdd("[PREV SWAG] " + prevPose.x() + ", " + prevPose.y() + ", " + prevPose.heading());
		}
		catch (Exception e)
		{
			DebugUtil.logAdd(e.getMessage());
		}

		DebugUtil.logAdd(" ");
		DebugUtil.logAdd("[VOLTAGE] " + explosher.getVoltage());

		if (pose != null)
		{
			DebugUtil.logAdd("[FOLLOWER] POSE: " + pose.x() + ", " + pose.y() + ", " + Math.toDegrees(pose.heading()));
		}
		else
		{
			DebugUtil.logAdd("[FOLLOWER] POSE: null");
		}

		DebugUtil.logAdd("[MODE] " + drive.mode());
		DebugUtil.logAdd("[SNAP] ACTIVE: " + drive.isSnapActive());
		DebugUtil.logAdd("[SNAP] TYPE: " + (drive.activeSnapType() != null ? drive.activeSnapType() : "NONE"));
		DebugUtil.logAdd("[SNAP] TARGET: " + drive.activeSnapPoint());
		DebugUtil.logAdd("[SNAP] RANGE: " + PurpleDrive.SNAP_RANGE);
		DebugUtil.logAdd("[SNAP] FOLLOWING: " + drive.isFollowing());
		DebugUtil.logAdd("[ZERO] ACTIVE: " + (drive.mode() == PurpleDrive.Mode.ZEROING));

		DebugUtil.logAdd("[BATTERY RPM] TARGET="
				+ String.format(Locale.US, "%.1f", explosher.getBatteryAdjustedRPM())
				+ " (BASE=" + Explosher.TARGET_RPM
				+ ", VOLTAGE=" + String.format(Locale.US, "%.2f", explosher.getVoltage())
				+ "V)");

		if (Constants.DEBUG_MODE)
		{
			DebugUtil.logAdd("[DEBUG] MODE ON");
			DebugUtil.logAdd("[DEBUG] RPM1 target: " + swagRPM + " current: " + explosher.getCurrentRPM(1));
			DebugUtil.logAdd("[DEBUG] RPM2 target: " + swagRPM2 + " current: " + explosher.getCurrentRPM(2));
			DebugUtil.logAdd("[DEBUG] Blocker target: " + debugBlockerPos + " actual: " + explosher.getPosition(Explosher.BLOCKER));
			DebugUtil.logAdd("[DEBUG] Flicker target: " + debugFlickerPos + " actual: " + explosher.getPosition(Explosher.FLICKER));
			DebugUtil.logAdd("[DEBUG] gamepad1 dpad = RPM | gamepad2 dpad = fingers");
		}
	}

	private void updatePanelsTelemetry()
	{
		Pose pose = drive.pose();

		if (pose != null)
		{
			double x = pose.x();
			double y = pose.y();
			double heading = pose.heading();

			panelsField.setStyle(robotStyle);
			panelsField.moveCursor(x, y);
			panelsField.circle(ROBOT_RADIUS);

			double headingX = x + Math.cos(heading) * ROBOT_RADIUS;
			double headingY = y + Math.sin(heading) * ROBOT_RADIUS;

			panelsField.moveCursor(x, y);
			panelsField.line(headingX, headingY);

			panelsTelemetry.addData("Robot X", x);
			panelsTelemetry.addData("Robot Y", y);
			panelsTelemetry.addData("Robot Heading (deg)", Math.toDegrees(heading));
		}

		panelsTelemetry.addData("Drive Mode",   drive.mode());
		panelsTelemetry.addData("Status",       "Running");
		panelsTelemetry.addData("Loop Time (ms)", getRuntime());

		panelsField.update();
		panelsTelemetry.update(telemetry);
	}
}
