package org.firstinspires.ftc.teamcode.Purple.Components.Lime;

import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Purple.Constants;
import org.firstinspires.ftc.teamcode.Purple.Controls;
import org.firstinspires.ftc.teamcode.Purple.Names;
import org.firstinspires.ftc.teamcode.Purple.Components.Motors.MotorConfig;
import org.firstinspires.ftc.teamcode.Purple.Components.OpMode.PurpleOpMode;
import org.firstinspires.ftc.teamcode.Purple.Components.Vaccum.Vaccum;
import org.firstinspires.ftc.teamcode.Purple.Memory.PurpleMemory;
import org.firstinspires.ftc.teamcode.Purple.Utils.DebugUtil;
import org.firstinspires.ftc.teamcode.Purple.Utils.MathUtil;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Pollen/Nector Chase", group = "PurpleTests")
@Configurable
public class PollenChaseTest extends PurpleOpMode
{
	public static double TURN_KP = 0.02;
	public static double DRIVE_KP = 0.05;
	public static double DRIVE_PRED_GAIN = 0.04;
	public static double TX_TOLERANCE = 3.0;
	public static double STOP_DIST_IN = 14.0;
	public static double MAX_POWER = 1.0;
	public static double SEARCH_SPIN_POWER = 0.20;
	public static double TX_ALIGN_THRESHOLD = 10.0;
	public static double REVERSE_TURN = -1.0;

	public static double CAMERA_HEIGHT_IN = 8.75;
	public static double TARGET_HEIGHT_IN = 1.8;
	public static double CAMERA_PITCH_DEG = 20.0;
	public static int PIPELINE_INDEX = 1;
	public static boolean AUTO_INTAKE = false;

	// Obstacle Avoidance Configuration
	public static boolean AVOID_OBSTACLES = true;
	public static double AVOID_SAFETY_MARGIN = 4.0;
	public static double AVOID_GAIN = 0.9;

	/**
	 * Represents a rectangular obstacle on the field centered at (x, y).
	 */
	public static class Obstacle
	{
		public double x;
		public double y;
		public double width;
		public double height;

		public Obstacle (double x, double y, double width, double height)
		{
			this.x = x;
			this.y = y;
			this.width = width;
			this.height = height;
		}

		public Obstacle (double x, double y, double size)
		{
			this(x, y, size, size);
		}

		public double getMinX ()
		{
			return x - width / 2.0;
		}

		public double getMaxX ()
		{
			return x + width / 2.0;
		}

		public double getMinY ()
		{
			return y - height / 2.0;
		}

		public double getMaxY ()
		{
			return y + height / 2.0;
		}
	}

	public static List<Obstacle> obstacles = new ArrayList<>(List.of(
			// Barriers
			new Obstacle(46.5, 72, 10, 45),
			new Obstacle(109, 71.5, 80, 142),

			// Flowers
			new Obstacle(2, 49, 10, 10),
			new Obstacle(48.5, 142, 10, 10)

    ));

	private Controls driver1;
	private Controls driver2;

	public MotorConfig fr;
	public MotorConfig fl;
	public MotorConfig br;
	public MotorConfig bl;

	private Follower follower;
	private Vaccum vaccum;

	public boolean fallback = false;
	private boolean autoChaseActive = false;
	private boolean autoChaseToggle = false;

	private int tuneParamIndex = 0;
	private static final String[] TUNE_PARAM_NAMES = {
			"TURN_KP", "DRIVE_KP", "DRIVE_PRED_GAIN", "TX_TOLERANCE", "STOP_DIST_IN",
			"MAX_POWER", "SEARCH_SPIN_POWER", "TX_ALIGN_THRESHOLD", "REVERSE_TURN", "CAMERA_PITCH_DEG"
	};
	private double stepSize = 0.005;
	private final double[] STEP_SIZES = { 0.001, 0.005, 0.01, 0.05, 0.1, 1.0 };
	private int stepSizeIndex = 1;

	private static final FieldManager panelsField = PanelsField.INSTANCE.getField();
	private final TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

	private static final Style robotStyle = new Style("", "#3F51B5", 2.0);
	private static final Style obstacleStyle = new Style("", "#FF5722", 1.0);
	private static final double ROBOT_RADIUS = 9.0;

	private double lastSeenTime = -10.0;
	private double lastTx = 0.0;
	private double lastDist = 0.0;
	private double lastUpdateTime = 0.0;
	private double txVelocity = 0.0;
	private double distVelocity = 0.0;
	private double lastTurn = 0.0;
	private double lastForward = 0.0;

	private int curPipe = 0;

	@Override
	public void create()
	{
		driver1 = new Controls(gamepad1);
		driver2 = new Controls(gamepad2);

		fr = new MotorConfig.Builder(hardwareMap, Names.FRONTRIGHT, MotorConfig.Position.EXPLOSHER, 415.2, 1620)
				.zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).build();
		fl = new MotorConfig.Builder(hardwareMap, Names.FRONTLEFT, MotorConfig.Position.EXPLOSHER, 415.2, 1620)
				.zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).inverted().build();
		br = new MotorConfig.Builder(hardwareMap, Names.BACKRIGHT, MotorConfig.Position.EXPLOSHER, 415.2, 1620)
				.zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).build();
		bl = new MotorConfig.Builder(hardwareMap, Names.BACKLEFT, MotorConfig.Position.EXPLOSHER, 415.2, 1620)
				.zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).inverted().build();

		follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
		PurpleMemory.initialize(hardwareMap, follower);
		follower.setPose(new Pose(9.5, 9.5, Math.toRadians(90)));

		vaccum = new Vaccum(hardwareMap);

		LimeUtil.start(hardwareMap, 100);
		LimeUtil.setPipeline(PIPELINE_INDEX);

		DebugUtil.setTelemetry(telemetry);
	}

	public void addObstacle(double x, double y, double width, double height)
	{
		obstacles.add(new Obstacle(x, y, width, height));
	}

	public void addObstacle(double x, double y, double size)
	{
		obstacles.add(new Obstacle(x, y, size, size));
	}

	public void clearObstacles()
	{
		obstacles.clear();
	}

	public List<Obstacle> getObstacles()
	{
		return obstacles;
	}

	@Override
	public void update()
	{
		driver1.update();
		driver2.update();

		PurpleMemory.Instance.update();
		LimeUtil.update();
		vaccum.update();

		updateRuntimeTuning();
		updateDrive();

		if (!fallback && follower != null)
		{
			follower.update();
		}

		updateVaccum();
		updateLime();
		updateTelemetry();
		updatePanelsTelemetry();
		DebugUtil.update();
	}

	@Override
	public void destroy()
	{
		if (follower != null)
		{
			follower.stop();
		}
		if (vaccum != null)
		{
			vaccum.stop();
		}
		LimeUtil.stop();
	}

	private void updateLime()
	{
		if (driver1.justPressed("start"))
		{
			if (curPipe == 0)
			{
				LimeUtil.setPipeline(2);
				curPipe++;
			}
			else if (curPipe == 1)
			{
				LimeUtil.setPipeline(3);
				curPipe++;
			}
			else if (curPipe == 2)
			{
				LimeUtil.setPipeline(1);
				curPipe = 0;
			}
		}
	}

	private void updateDrive()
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

		if (autoChaseActive)
		{
			chasePollen();
		}
		else
		{
			// Gamepad Y axis is negative when pushed forward in FTC
			double rawForward = -gamepad1.left_stick_y;
			double rawStrafe = -gamepad1.left_stick_x;
			double turn = -gamepad1.right_stick_x * Constants.DRIVE_POWER_SCALE;

			double forward = rawForward * Constants.DRIVE_POWER_SCALE;
			double strafe = rawStrafe * Constants.DRIVE_POWER_SCALE;

			drive(forward, strafe, turn);
		}
	}

	public boolean chasePollen()
	{
		double currentTime = getRuntime();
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

			if (AUTO_INTAKE && (distFiltered <= STOP_DIST_IN + 4.0) && (Math.abs(txFiltered) < TX_ALIGN_THRESHOLD))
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

	private void drive(double forward, double strafe, double turn)
	{
		double[] safeDrive = applyObstacleAvoidance(forward, strafe);
		double safeForward = safeDrive[0];
		double safeStrafe = safeDrive[1];

		if (!fallback && follower != null)
		{
			ManualDrive.driveOrHold(follower, safeForward, safeStrafe, turn);
		}
		else
		{
			double sDirect = -safeStrafe;
			double tDirect = -turn;

			double flPower = safeForward + sDirect + tDirect;
			double frPower = safeForward - sDirect - tDirect;
			double blPower = safeForward - sDirect + tDirect;
			double brPower = safeForward + sDirect - tDirect;

			fl.setPower(flPower);
			fr.setPower(frPower);
			bl.setPower(blPower);
			br.setPower(brPower);
		}
	}

	/**
	 * Computes repulsive vector forces and velocity projections to avoid specified square obstacles.
	 */
	public double[] applyObstacleAvoidance(double forward, double strafe)
	{
		if (!AVOID_OBSTACLES || obstacles.isEmpty() || follower == null)
		{
			return new double[]{ forward, strafe };
		}

		Pose pose = follower.pose();
		if (pose == null)
		{
			return new double[]{ forward, strafe };
		}

		double rx = pose.x();
		double ry = pose.y();
		double heading = pose.heading();

		double cosH = Math.cos(heading);
		double sinH = Math.sin(heading);

		// Convert robot frame requested drive vector into field frame
		double cmdFx = forward * cosH - strafe * sinH;
		double cmdFy = forward * sinH + strafe * cosH;

		double repulsionX = 0.0;
		double repulsionY = 0.0;

		double avoidanceRadius = ROBOT_RADIUS + AVOID_SAFETY_MARGIN;

		for (Obstacle obs : obstacles)
		{
			double halfW = obs.width / 2.0;
			double halfH = obs.height / 2.0;
			double closestX = MathUtil.clamp(rx, obs.x - halfW, obs.x + halfW);
			double closestY = MathUtil.clamp(ry, obs.y - halfH, obs.y + halfH);

			double vecX = rx - closestX;
			double vecY = ry - closestY;
			double dist = Math.hypot(vecX, vecY);

			if (dist < avoidanceRadius)
			{
				double nx, ny;
				if (dist > 0.001)
				{
					nx = vecX / dist;
					ny = vecY / dist;
				}
				else
				{
					// Robot is on/inside the obstacle boundary — push away from
					// the obstacle centre instead of using heading (which could
					// be pointing straight into the obstacle).
					double dx = rx - obs.x;
					double dy = ry - obs.y;
					double d = Math.hypot(dx, dy);
					if (d > 0.001) { nx = dx / d; ny = dy / d; }
					else            { nx = cosH;  ny = sinH; }
					dist = 0.001;
				}

				// If moving towards the obstacle, remove velocity component pointing into obstacle
				double dot = cmdFx * nx + cmdFy * ny;
				if (dot < 0.0)
				{
					cmdFx -= dot * nx;
					cmdFy -= dot * ny;
				}

				// Calculate quadratic repulsive force away from obstacle edge
				double penetration = avoidanceRadius - dist;
				double normPen = penetration / avoidanceRadius;
				double strength = AVOID_GAIN * (normPen * normPen);

				repulsionX += nx * strength;
				repulsionY += ny * strength;
			}
		}

		cmdFx += repulsionX;
		cmdFy += repulsionY;

		// Convert modified field frame velocity vector back to robot frame
		double adjForward = cmdFx * cosH + cmdFy * sinH;
		double adjStrafe = -cmdFx * sinH + cmdFy * cosH;

		adjForward = MathUtil.clamp(adjForward, -MAX_POWER, MAX_POWER);
		adjStrafe = MathUtil.clamp(adjStrafe, -MAX_POWER, MAX_POWER);

		return new double[]{ adjForward, adjStrafe };
	}

	private void updateRuntimeTuning()
	{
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

		double change = driver2.justPressed("dpad_right") ? stepSize : (driver2.justPressed("dpad_left") ? -stepSize : 0.0);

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

	private void updateVaccum()
	{
		if (driver2.isPressed("a"))
		{
			vaccum.setPower(1.0);
		}
		else if (driver2.isPressed("b"))
		{
			vaccum.setPower(-0.35);
		}
		else if (!autoChaseActive)
		{
			vaccum.setPower(0.0);
		}
	}

	private void updateTelemetry()
	{
		boolean hasTarget = LimeUtil.hasValidTarget();
		LLResult result = LimeUtil.getResult();
		double tx = (result != null && result.isValid()) ? result.getTx() : 0.0;
		double ty = (result != null && result.isValid()) ? result.getTy() : 0.0;
		double dist = distanceToBall(ty);

		DebugUtil.logAdd("=== LIME POLLEN CHASER ===");
		DebugUtil.logAdd("[MODE] AUTO CHASE: " + (autoChaseActive ? "ACTIVE" : "MANUAL") + " (Hold LT/A or Toggle X)");
		DebugUtil.logAdd("[TARGET] VALID: " + hasTarget + " | TX: " + String.format(Locale.US, "%.2f deg", tx) + " | TY: " + String.format(Locale.US, "%.2f deg", ty));
		DebugUtil.logAdd("[DISTANCE] ESTIMATED: " + String.format(Locale.US, "%.2f in", dist) + " (Stop Dist: " + String.format(Locale.US, "%.1f in", STOP_DIST_IN) + ")");
		DebugUtil.logAdd("[OBSTACLES] COUNT: " + obstacles.size() + " | AVOIDANCE: " + (AVOID_OBSTACLES ? "ENABLED" : "DISABLED"));
		DebugUtil.logAdd("[INPUT] Stick Y: " + String.format(Locale.US, "%.2f", gamepad1.left_stick_y) + " | Stick X: " + String.format(Locale.US, "%.2f", gamepad1.left_stick_x));

		DebugUtil.logAdd("--- RUNTIME TUNING (Driver 2 D-Pad & Bumpers) ---");
		DebugUtil.logAdd("SELECTED: > " + TUNE_PARAM_NAMES[tuneParamIndex] + " < (Step: " + stepSize + ")");
		DebugUtil.logAdd(String.format(Locale.US, "TURN_KP: %.4f | DRIVE_KP: %.4f | PRED_GAIN: %.4f", TURN_KP, DRIVE_KP, DRIVE_PRED_GAIN));
		DebugUtil.logAdd(String.format(Locale.US, "TX_TOLERANCE: %.1f deg | STOP_DIST: %.1f in", TX_TOLERANCE, STOP_DIST_IN));
		DebugUtil.logAdd(String.format(Locale.US, "MAX_POWER: %.2f | SEARCH_SPIN: %.2f", MAX_POWER, SEARCH_SPIN_POWER));
		DebugUtil.logAdd(String.format(Locale.US, "ALIGN_THRESH: %.1f deg | PITCH_DEG: %.1f deg", TX_ALIGN_THRESHOLD, CAMERA_PITCH_DEG));
	}

	private void updatePanelsTelemetry()
	{
		Pose pose = follower != null ? follower.pose() : null;

		// Render Rectangular Obstacles on Panels Field Map
		for (Obstacle obs : obstacles)
		{
			double minX = obs.getMinX();
			double maxX = obs.getMaxX();
			double minY = obs.getMinY();
			double maxY = obs.getMaxY();

			panelsField.setStyle(obstacleStyle);
			panelsField.moveCursor(minX, minY);
			panelsField.line(maxX, minY);
			panelsField.line(maxX, maxY);
			panelsField.line(minX, maxY);
			panelsField.line(minX, minY);
		}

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

		panelsTelemetry.addData("Auto Chase", autoChaseActive ? "ACTIVE" : "MANUAL");
		panelsTelemetry.addData("Target Valid", LimeUtil.hasValidTarget());
		panelsTelemetry.addData("Target TX", LimeUtil.getTx());
		panelsTelemetry.addData("Target TY", LimeUtil.getTy());
		panelsTelemetry.addData("Obstacle Avoidance", AVOID_OBSTACLES ? "ENABLED" : "DISABLED");
		panelsTelemetry.addData("Obstacle Count", obstacles.size());
		panelsTelemetry.addData("Loop Time (ms)", getRuntime());

		panelsField.update();
		panelsTelemetry.update(telemetry);
	}
}