package org.firstinspires.ftc.teamcode.Purple.Components.Drive;

import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Purple.Components.Lime.LimeUtil;
import org.firstinspires.ftc.teamcode.Purple.Components.Motors.MotorConfig;
import org.firstinspires.ftc.teamcode.Purple.Components.Vaccum.Vaccum;
import org.firstinspires.ftc.teamcode.Purple.Constants;
import org.firstinspires.ftc.teamcode.Purple.Controls;
import org.firstinspires.ftc.teamcode.Purple.Names;
import org.firstinspires.ftc.teamcode.Purple.Utils.MathUtil;

@Configurable
public class PurpleDrive
{
	public enum DriveType
	{
		TELEOP,
		CHASE,
		PATH_FOLLOWING,
		STOPPED
	}

	private DriveType driveType = DriveType.TELEOP;
	private boolean paused = false;

	private Follower follower;
	private Controls driver1;
	private Controls driver2;
	private Vaccum vaccum;

	// Fallback Drive Motors
	public MotorConfig fr;
	public MotorConfig fl;
	public MotorConfig br;
	public MotorConfig bl;

	public boolean fallback = false;

	// --- TeleOp Drive Constants & State ---
	public static double SNAP_RANGE = 20.0;
	public static boolean FIELD_CENTRIC = false;

	public static Pose[] POLLEN_SNAP_POINTS =
			{
					new Pose(65, 11, Math.toRadians(270)),
					new Pose(48, 124, Math.toRadians(90)),
					new Pose(37, 19, Math.toRadians(230)),
					new Pose(32, 122, Math.toRadians(120)),
			};

	public static Pose[] NECTAR_SNAP_POINTS =
			{
					new Pose(52, 11, Math.toRadians(270)),
					new Pose(65, 130, Math.toRadians(90)),
					new Pose(21.5, 24, Math.toRadians(230)),
					new Pose(39, 125, Math.toRadians(128)),
			};

	private boolean snapActive = false;
	private boolean isPollenSnap = false;
	private Pose activeSnapPoint = null;
	private boolean wasSnapArrived = false;
	private boolean zeroing = false;

	// --- Chase Drive Constants & State ---
	public static double TURN_KP = 0.02;
	public static double DRIVE_KP = 0.03;
	public static double DRIVE_PRED_GAIN = 0.055;
	public static double TX_TOLERANCE = 3.0;
	public static double STOP_DIST_IN = 14.0;
	public static double MAX_POWER = 0.6;
	public static double SEARCH_SPIN_POWER = 0.20;
	public static double TX_ALIGN_THRESHOLD = 10.0;
	public static double REVERSE_TURN = -1.0;

	public static double CAMERA_HEIGHT_IN = 14.5;
	public static double TARGET_HEIGHT_IN = 1.8;
	public static double CAMERA_PITCH_DEG = 45.0;
	public static int PIPELINE_INDEX = 1;
	public static boolean AUTO_INTAKE = false;

	private boolean autoChaseActive = false;
	private boolean autoChaseToggle = false;

	private double lastSeenTime = -10.0;
	private double lastTx = 0.0;
	private double lastDist = 0.0;
	private double lastUpdateTime = 0.0;
	private double txVelocity = 0.0;
	private double distVelocity = 0.0;
	private double lastTurn = 0.0;
	private double lastForward = 0.0;

	// Runtime tuning state for Chase mode
	private int tuneParamIndex = 0;
	private static final String[] TUNE_PARAM_NAMES = {
			"TURN_KP", "DRIVE_KP", "DRIVE_PRED_GAIN", "TX_TOLERANCE", "STOP_DIST_IN",
			"MAX_POWER", "SEARCH_SPIN_POWER", "TX_ALIGN_THRESHOLD", "REVERSE_TURN", "CAMERA_PITCH_DEG"
	};
	private double stepSize = 0.005;
	private final double[] STEP_SIZES = { 0.001, 0.005, 0.01, 0.05, 0.1, 1.0 };
	private int stepSizeIndex = 1;

	public PurpleDrive(HardwareMap hardwareMap, Follower follower)
	{
		this(hardwareMap, follower, null, null, null);
	}

	public PurpleDrive(HardwareMap hardwareMap, Follower follower, Controls driver1, Controls driver2)
	{
		this(hardwareMap, follower, driver1, driver2, null);
	}

	public PurpleDrive(HardwareMap hardwareMap, Follower follower, Controls driver1, Controls driver2, Vaccum vaccum)
	{
		this.follower = follower;
		this.driver1 = driver1;
		this.driver2 = driver2;
		this.vaccum = vaccum;
		initMotors(hardwareMap);
	}

	private void initMotors(HardwareMap hardwareMap)
	{
		fr = new MotorConfig.Builder(hardwareMap, Names.FRONTRIGHT, MotorConfig.Position.EXPLOSHER, 415.2, 1620)
				.zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE)
				.build();

		fl = new MotorConfig.Builder(hardwareMap, Names.FRONTLEFT, MotorConfig.Position.EXPLOSHER, 415.2, 1620)
				.zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE)
				.inverted()
				.build();

		br = new MotorConfig.Builder(hardwareMap, Names.BACKRIGHT, MotorConfig.Position.EXPLOSHER, 415.2, 1620)
				.zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE)
				.build();

		bl = new MotorConfig.Builder(hardwareMap, Names.BACKLEFT, MotorConfig.Position.EXPLOSHER, 415.2, 1620)
				.zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE)
				.inverted()
				.build();
	}

	// --- Mode and Control Settings ---

	public void setDriveType(DriveType type)
	{
		this.driveType = type;
	}

	public DriveType getDriveType()
	{
		return driveType;
	}

	public void pause()
	{
		this.paused = true;
	}

	public void resume()
	{
		this.paused = false;
	}

	public boolean isPaused()
	{
		return paused;
	}

	public void setControls(Controls driver1, Controls driver2)
	{
		this.driver1 = driver1;
		this.driver2 = driver2;
	}

	public void setVaccum(Vaccum vaccum)
	{
		this.vaccum = vaccum;
	}

	public void setFollower(Follower follower)
	{
		this.follower = follower;
	}

	public Follower getFollower()
	{
		return follower;
	}

	public void update()
	{
		update(0.0);
	}

	public void update(double currentTime)
	{
		if (paused)
		{
			return;
		}

		switch (driveType)
		{
			case TELEOP:
				updateTeleOpDrive();
				break;
			case CHASE:
				updateChaseDrive(currentTime);
				break;
			case PATH_FOLLOWING:
				break;
			case STOPPED:
				drive(0.0, 0.0, 0.0);
				break;
		}

		if (!fallback && follower != null
				&& driveType != DriveType.PATH_FOLLOWING
				&& driveType != DriveType.STOPPED)
		{
			follower.update();
		}
	}

	/**
	 * Central drive entry point.
	 *
	 * Uses ManualDrive convention for strafe/turn:
	 *   forward > 0  = robot forward
	 *   strafe  > 0  = robot strafes LEFT   (caller must negate right-stick X)
	 *   turn    > 0  = robot turns LEFT     (caller must negate right-stick X)
	 *
	 * These match what TeleOp and PollenChaseTest pass to ManualDrive.
	 */
	public void drive(double forward, double strafe, double turn)
	{
		if (!fallback && follower != null)
		{
			// NOTE: forward must be POSITIVE for "go forward".
			ManualDrive.driveOrHold(follower, -forward, strafe, turn);
		}
		else
		{
			// Convert ManualDrive strafe/turn (positive = left) into raw
			// motor-mix convention (positive = right) before mixing.
			double sDirect = -strafe;
			double tDirect = -turn;

			double flPower = forward + sDirect + tDirect;
			double frPower = forward - sDirect - tDirect;
			double blPower = forward - sDirect + tDirect;
			double brPower = forward + sDirect - tDirect;

			if (fl != null) fl.setPower(flPower);
			if (fr != null) fr.setPower(frPower);
			if (bl != null) bl.setPower(blPower);
			if (br != null) br.setPower(brPower);
		}
	}

	public void updateTeleOpDrive()
	{
		if (driver1 == null)
		{
			return;
		}

		boolean rightBumperDown = driver1.isPressed("right_bumper");
		boolean leftBumperDown = driver1.isPressed("left_bumper");

		boolean fallbackCombo = driver1.isPressed("y") && driver1.isPressed("start") && driver1.isPressed("right_bumper");
		boolean zeroCombo = driver1.isPressed("y") && driver1.isPressed("start") && !driver1.isPressed("right_bumper");

		if (fallbackCombo)
		{
			fallback = true;
			updateFallbackDrive();
			return;
		}

		if (fallback)
		{
			updateFallbackDrive();
			return;
		}

		if (zeroCombo)
		{
			if (!zeroing)
			{
				snapActive = false;
				activeSnapPoint = null;
				isPollenSnap = false;

				if (follower != null)
				{
					follower.stop();
					follower.setPose(new Pose(10, 132, 270));
					follower.hold(new Pose(10, 132, 270));
				}
				zeroing = true;
			}

			if (follower != null)
			{
				follower.hold(new Pose(0, 0, 0));
			}
			return;
		}

		if (zeroing)
		{
			zeroing = false;
			drive(0.05, 0.05, 0.05);
			return;
		}

		// Snap logic
		if (!snapActive)
		{
			if (driver1.justPressed("left_bumper"))
			{
				startSnap(POLLEN_SNAP_POINTS, true);
			}
			else if (driver1.justPressed("right_bumper"))
			{
				startSnap(NECTAR_SNAP_POINTS, false);
			}
		}

		if (snapActive)
		{
			boolean snapArrived = follower != null && !follower.isBusy();
			if (snapArrived && !wasSnapArrived)
			{
				driver1.vibrate(500);
			}
			wasSnapArrived = snapArrived;

			boolean holding = isPollenSnap ? leftBumperDown : rightBumperDown;
			if (holding)
			{
				return;
			}

			if (follower != null)
			{
				follower.stop();
			}
			activeSnapPoint = null;
			snapActive = false;
			isPollenSnap = false;
			wasSnapArrived = false;
		}
		else
		{
			wasSnapArrived = false;
		}

		double rawForward = -driver1.getLeftStickY();
		double rawStrafe  = -driver1.getLeftStickX();
		double turn       = -driver1.getRightStickX() * Constants.DRIVE_POWER_SCALE;

		double forward;
		double strafe;

		if (FIELD_CENTRIC && follower != null)
		{
			Pose currentPose = follower.pose();
			if (currentPose != null)
			{
				double heading = currentPose.heading();
				forward = rawForward * Math.cos(heading) + rawStrafe * Math.sin(heading);
				strafe  = -rawForward * Math.sin(heading) + rawStrafe * Math.cos(heading);
			}
			else
			{
				forward = rawForward;
				strafe  = rawStrafe;
			}
		}
		else
		{
			forward = rawForward;
			strafe  = rawStrafe;
		}

		forward *= Constants.DRIVE_POWER_SCALE;
		strafe  *= Constants.DRIVE_POWER_SCALE;

		drive(forward, strafe, turn);
	}

	/**
	 * Fallback (direct motor) drive. Uses raw stick signs:
	 *   strafe > 0 => strafe RIGHT
	 *   turn   > 0 => turn   RIGHT
	 * Matches the working TeleOp.updateFallbackDrive() exactly.
	 */
	public void updateFallbackDrive()
	{
		if (driver1 == null) return;

		double rawForward = -driver1.getLeftStickY();
		double rawStrafe  =  driver1.getLeftStickX();
		double turn       =  driver1.getRightStickX() * Constants.DRIVE_POWER_SCALE;

		double forward = rawForward * Constants.DRIVE_POWER_SCALE;
		double strafe  = rawStrafe  * Constants.DRIVE_POWER_SCALE;

		double flPower = forward + strafe + turn;
		double frPower = forward - strafe - turn;
		double blPower = forward - strafe + turn;
		double brPower = forward + strafe - turn;

		if (fl != null) fl.setPower(flPower);
		if (fr != null) fr.setPower(frPower);
		if (bl != null) bl.setPower(blPower);
		if (br != null) br.setPower(brPower);
	}

	public void startSnap(Pose[] points, boolean pollen)
	{
		if (follower == null) return;

		Pose currentPose = follower.pose();
		if (currentPose == null) return;

		Pose best = null;
		double bestDist = Double.MAX_VALUE;

		for (Pose point : points)
		{
			double dx = point.x() - currentPose.x();
			double dy = point.y() - currentPose.y();
			double distance = Math.sqrt(dx * dx + dy * dy);

			if (distance <= SNAP_RANGE && distance < bestDist)
			{
				bestDist = distance;
				best = point;
			}
		}

		if (best == null) return;

		follower.hold(best);

		activeSnapPoint = best;
		snapActive = true;
		isPollenSnap = pollen;
	}

	public void cancelSnap()
	{
		if (snapActive && follower != null)
		{
			follower.stop();
		}
		snapActive = false;
		activeSnapPoint = null;
		isPollenSnap = false;
		wasSnapArrived = false;
	}

	public void stop()
	{
		if (follower != null) follower.stop();
		if (fl != null) fl.setPower(0);
		if (fr != null) fr.setPower(0);
		if (bl != null) bl.setPower(0);
		if (br != null) br.setPower(0);
		snapActive = false;
		activeSnapPoint = null;
		isPollenSnap = false;
		wasSnapArrived = false;
	}

	public void updateChaseDrive(double currentTime)
	{
		if (driver1 != null)
		{
			if (driver1.isPressed("y") && driver1.isPressed("start") && driver1.isPressed("right_bumper"))
			{
				fallback = true;
			}

			if (driver1.justPressed("x"))
			{
				autoChaseToggle = !autoChaseToggle;
			}

			boolean holdAutoChase = driver1.isPressed("left_trigger") || driver1.isPressed("a");
			autoChaseActive = autoChaseToggle || holdAutoChase;
		}

		if (driver2 != null)
		{
			updateRuntimeTuning();
		}

		if (autoChaseActive)
		{
			chasePollen(currentTime);
		}
		else if (driver1 != null)
		{
			double rawForward = driver1.getLeftStickY();
			double rawStrafe  = -driver1.getLeftStickX();
			double turn       = -driver1.getRightStickX() * Constants.DRIVE_POWER_SCALE;

			double forward = rawForward * Constants.DRIVE_POWER_SCALE;
			double strafe  = rawStrafe  * Constants.DRIVE_POWER_SCALE;

			drive(forward, strafe, turn);
		}
		else
		{
			drive(0.0, 0.0, 0.0);
		}
	}

	public boolean chasePollen(double currentTime)
	{
		boolean hasTarget = LimeUtil.hasValidTarget();
		LLResult result = hasTarget ? LimeUtil.getResult() : null;
		boolean validResult = result != null && result.isValid();

		if (validResult)
		{
			lastSeenTime = currentTime;
			double tx = result.getTx();
			double ty = result.getTy();
			double rawDist = distanceToBall(ty);

			double dt = lastUpdateTime > 0.0 ? Math.max(0.01, currentTime - lastUpdateTime) : 0.02;

			// Low-Pass Filter on tx and dist to remove camera noise and eliminate motor jitter
			double alpha = 0.35;
			double txFiltered = (lastUpdateTime > 0.0) ? (alpha * tx + (1.0 - alpha) * lastTx) : tx;
			double distFiltered = (lastUpdateTime > 0.0) ? (alpha * rawDist + (1.0 - alpha) * lastDist) : rawDist;

			// Velocity estimation on filtered signals
			txVelocity = (txFiltered - lastTx) / dt;
			distVelocity = (distFiltered - lastDist) / dt;

			lastTx = txFiltered;
			lastDist = distFiltered;
			lastUpdateTime = currentTime;

			// Turning equation (positive TURN_KP, REVERSE_TURN defaults to -1.0)
			double turn = clip(txFiltered * TURN_KP * REVERSE_TURN);

			// Forward driving equation (positive DRIVE_KP)
			double distError = distFiltered - STOP_DIST_IN;
			double alignmentFactor = MathUtil.clamp(1.0 - (Math.abs(txFiltered) / 30.0), 0.15, 1.0);
			double forward = clip(distError * DRIVE_KP * alignmentFactor);

			lastTurn = turn;
			lastForward = forward;

			drive(forward, 0.0, turn);

			boolean centeredAndAtDistance = Math.abs(txFiltered) < TX_TOLERANCE && Math.abs(distError) <= 2.0;

			if (AUTO_INTAKE && (distFiltered <= STOP_DIST_IN + 4.0)
					&& (Math.abs(txFiltered) < TX_ALIGN_THRESHOLD) && vaccum != null)
			{
				vaccum.setPower(1.0);
			}

			return centeredAndAtDistance;
		}
		else
		{
			double timeSinceLost = currentTime - lastSeenTime;

			if (timeSinceLost <= 1.5)
			{
				double decay = Math.max(0.0, 1.0 - (timeSinceLost / 1.5));
				double predTurn = clip(lastTurn + (txVelocity * 0.005 * REVERSE_TURN));
				double predForward = clip(Math.max(0.0, lastForward) + (distVelocity * DRIVE_PRED_GAIN));

				drive(predForward * decay, 0.0, predTurn * decay);
			}
			else
			{
				drive(0.0, 0.0, SEARCH_SPIN_POWER);
			}
			return false;
		}
	}

	public double distanceToBall(double ty)
	{
		double deltaH = CAMERA_HEIGHT_IN - TARGET_HEIGHT_IN;
		double angleRad = Math.toRadians(CAMERA_PITCH_DEG - ty);
		if (Math.tan(angleRad) <= 0.0)
		{
			return 0.0;
		}
		return deltaH / Math.tan(angleRad);
	}

	private double clip(double p)
	{
		return Math.max(-MAX_POWER, Math.min(MAX_POWER, p));
	}

	public void updateRuntimeTuning()
	{
		if (driver2 == null) return;

		if (driver2.justPressed("dpad_up"))
		{
			tuneParamIndex = (tuneParamIndex - 1 + TUNE_PARAM_NAMES.length) % TUNE_PARAM_NAMES.length;
		}
		if (driver2.justPressed("dpad_down"))
		{
			tuneParamIndex = (tuneParamIndex + 1) % TUNE_PARAM_NAMES.length;
		}

		if (driver2.justPressed("right_bumper"))
		{
			stepSizeIndex = (stepSizeIndex + 1) % STEP_SIZES.length;
			stepSize = STEP_SIZES[stepSizeIndex];
		}
		if (driver2.justPressed("left_bumper"))
		{
			stepSizeIndex = (stepSizeIndex - 1 + STEP_SIZES.length) % STEP_SIZES.length;
			stepSize = STEP_SIZES[stepSizeIndex];
		}

		double change = driver2.justPressed("dpad_right") ? stepSize
				: (driver2.justPressed("dpad_left") ? -stepSize : 0.0);

		if (change != 0.0)
		{
			switch (tuneParamIndex)
			{
				case 0: TURN_KP = Math.max(0.0, TURN_KP + change); break;
				case 1: DRIVE_KP = Math.max(0.0, DRIVE_KP + change); break;
				case 2: DRIVE_PRED_GAIN = Math.max(0.0, DRIVE_PRED_GAIN + change); break;
				case 3: TX_TOLERANCE = Math.max(0.1, TX_TOLERANCE + change); break;
				case 4: STOP_DIST_IN = Math.max(0.0, STOP_DIST_IN + change); break;
				case 5: MAX_POWER = MathUtil.clamp(MAX_POWER + change, 0.05, 1.0); break;
				case 6: SEARCH_SPIN_POWER = MathUtil.clamp(SEARCH_SPIN_POWER + change, -1.0, 1.0); break;
				case 7: TX_ALIGN_THRESHOLD = Math.max(1.0, TX_ALIGN_THRESHOLD + change); break;
				case 8: REVERSE_TURN = (REVERSE_TURN > 0.0) ? -1.0 : 1.0; break;
				case 9: CAMERA_PITCH_DEG = MathUtil.clamp(CAMERA_PITCH_DEG + change, -45.0, 85.0); break;
			}
		}

		if (driver2.justPressed("y"))
		{
			TURN_KP = 0.02;
			DRIVE_KP = 0.03;
			DRIVE_PRED_GAIN = 0.055;
			TX_TOLERANCE = 3.0;
			STOP_DIST_IN = 14.0;
			MAX_POWER = 0.6;
			SEARCH_SPIN_POWER = 0.20;
			TX_ALIGN_THRESHOLD = 10.0;
			REVERSE_TURN = -1.0;
			CAMERA_PITCH_DEG = 45.0;
		}
	}

	public boolean isSnapActive()     { return snapActive; }
	public boolean isPollenSnap()     { return isPollenSnap; }
	public Pose    getActiveSnapPoint() { return activeSnapPoint; }
	public boolean isSnapArrived()    { return wasSnapArrived; }
	public boolean isZeroing()        { return zeroing; }
	public boolean isAutoChaseActive() { return autoChaseActive; }
	public boolean isFallback()       { return fallback; }

	public void setAutoChaseActive(boolean active) { this.autoChaseActive = active; }

	public int getTuneParamIndex()    { return tuneParamIndex; }
	public String getTuneParamName()  { return TUNE_PARAM_NAMES[tuneParamIndex]; }
	public double getStepSize()       { return stepSize; }
}