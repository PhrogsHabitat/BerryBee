package org.firstinspires.ftc.teamcode.Purple.Components.Lime;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Purple.Components.Drive.PurpleDrive;
import org.firstinspires.ftc.teamcode.Purple.Components.OpMode.PurpleOpMode;
import org.firstinspires.ftc.teamcode.Purple.Components.Vaccum.Vaccum;
import org.firstinspires.ftc.teamcode.Purple.Controls;
import org.firstinspires.ftc.teamcode.Purple.Memory.PurpleMemory;
import org.firstinspires.ftc.teamcode.Purple.Utils.DebugUtil;
import org.firstinspires.ftc.teamcode.Purple.Utils.MathUtil;

import java.util.List;
import java.util.Locale;

@TeleOp(name = "Pollen/Nector Chase", group = "PurpleTests")
@Configurable
public class PollenChaseTest extends PurpleOpMode
{

	// Pipeline used on startup
	public static int PIPELINE_INDEX = 1;

	// Runtime tuning
	private int tuneParamIndex = 0;
	private static final String[] TUNE_PARAM_NAMES = {
			"TURN_KP", "DRIVE_KP", "DRIVE_PRED_GAIN", "TX_TOLERANCE", "STOP_DIST_IN",
			"MAX_POWER", "SEARCH_SPIN_POWER", "TX_ALIGN_THRESHOLD", "STABLE_TX_TOLERANCE", "MAX_TARGET_TX_VEL", "STABLE_TIME_SEC", "REVERSE_TURN", "CAMERA_PITCH_DEG",
			"CAM_FWD_OFF_IN", "CAM_LAT_OFF_IN", "POLLEN_OBS_MARGIN", "INTAKE_PUSH_DUR", "ATTEMPT_TIMEOUT", "TIMEOUT_COOLDOWN", "DIST_GATE_IN"
	};
	private double stepSize = 0.005;
	private final double[] STEP_SIZES = { 0.001, 0.005, 0.01, 0.05, 0.1, 1.0 };
	private int stepSizeIndex = 1;

	private Controls driver1;
	private Controls driver2;

	private PurpleDrive drive;
	private Vaccum vaccum;

	private boolean fallback = false;
	private boolean autoChaseActive = false;
	private boolean autoChaseToggle = false;

	private int curPipe = 0;

	private static final FieldManager panelsField = PanelsField.INSTANCE.getField();
	private final TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

	private static final Style robotStyle = new Style("", "#3F51B5", 2.0);
	private static final Style obstacleStyle = new Style("", "#FF5722", 1.0);
	private static final double ROBOT_RADIUS = 9.0;

	@Override
	public void create()
	{
		driver1 = new Controls(gamepad1);
		driver2 = new Controls(gamepad2);

		vaccum = new Vaccum(hardwareMap);
		drive = new PurpleDrive(hardwareMap, vaccum);
		drive.setPose(new Pose(56, 10, Math.toRadians(270)));

		PurpleDrive.startLime(hardwareMap, PIPELINE_INDEX);

		DebugUtil.setTelemetry(telemetry);
	}

	public void addObstacle(double x, double y, double width, double height)
	{
		PurpleDrive.obstacles.add(new PurpleDrive.Obstacle(x, y, width, height));
	}

	public void addObstacle(double x, double y, double size)
	{
		PurpleDrive.obstacles.add(new PurpleDrive.Obstacle(x, y, size));
	}

	public void clearObstacles()
	{
		PurpleDrive.obstacles.clear();
	}

	public List<PurpleDrive.Obstacle> getObstacles()
	{
		return PurpleDrive.obstacles;
	}

	@Override
	public void update()
	{
		driver1.update();
		driver2.update();

		PurpleMemory.Instance.update();
		LimeUtil.update();

		updateRuntimeTuning();
		updateDrive();

		drive.update();

		updateVaccum();
		updateLime();
		updateTelemetry();
		DebugUtil.flush();
		updatePanelsTelemetry();
	}

	@Override
	public void destroy()
	{
		drive.destroy();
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
			drive.setFallback(true);
		}

		if (driver1.justPressed("x"))
		{
			autoChaseToggle = !autoChaseToggle;
		}

		boolean holdAutoChase = driver1.isPressed("left_trigger") || driver1.isPressed("a");
		autoChaseActive = autoChaseToggle || holdAutoChase;

		if (autoChaseActive)
		{
			if (drive.mode() != PurpleDrive.Mode.CHASE)
			{
				drive.chasePollen();
			}
			return;
		}

		if (drive.mode() == PurpleDrive.Mode.CHASE)
		{
			drive.manual();
		}

		// Gamepad Y axis is negative when pushed forward in FTC.
		// PurpleDrive applies Constants.DRIVE_POWER_SCALE internally.
		drive.setInputs(
				-gamepad1.left_stick_y,
				-gamepad1.left_stick_x,
				-gamepad1.right_stick_x
		);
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
				case 0: PurpleDrive.TURN_KP = Math.max(0.0, PurpleDrive.TURN_KP + change); break;
				case 1: PurpleDrive.DRIVE_KP = Math.max(0.0, PurpleDrive.DRIVE_KP + change); break;
				case 2: PurpleDrive.DRIVE_PRED_GAIN = Math.max(0.0, PurpleDrive.DRIVE_PRED_GAIN + change); break;
				case 3: PurpleDrive.TX_TOLERANCE = Math.max(0.1, PurpleDrive.TX_TOLERANCE + change); break;
				case 4: PurpleDrive.STOP_DIST_IN = Math.max(0.0, PurpleDrive.STOP_DIST_IN + change); break;
				case 5: PurpleDrive.MAX_POWER = MathUtil.clamp(PurpleDrive.MAX_POWER + change, 0.05, 1.0); break;
				case 6: PurpleDrive.SEARCH_SPIN_POWER = MathUtil.clamp(PurpleDrive.SEARCH_SPIN_POWER + change, -1.0, 1.0); break;
				case 7: PurpleDrive.TX_ALIGN_THRESHOLD = Math.max(1.0, PurpleDrive.TX_ALIGN_THRESHOLD + change); break;
				case 8: PurpleDrive.STABLE_TX_TOLERANCE = Math.max(0.5, PurpleDrive.STABLE_TX_TOLERANCE + change); break;
				case 9: PurpleDrive.MAX_TARGET_TX_VELOCITY = Math.max(0.0, PurpleDrive.MAX_TARGET_TX_VELOCITY + change * 10.0); break;
				case 10: PurpleDrive.STABLE_TIME_SEC = Math.max(0.0, PurpleDrive.STABLE_TIME_SEC + change * 0.05); break;
				case 11: PurpleDrive.REVERSE_TURN = (PurpleDrive.REVERSE_TURN > 0.0) ? -1.0 : 1.0; break;
				case 12: PurpleDrive.CAMERA_PITCH_DEG = MathUtil.clamp(PurpleDrive.CAMERA_PITCH_DEG + change, -45.0, 85.0); break;
				case 13: PurpleDrive.CAMERA_FORWARD_OFFSET_IN += change; break;
				case 14: PurpleDrive.CAMERA_LATERAL_OFFSET_IN += change; break;
				case 15: PurpleDrive.POLLEN_OBSTACLE_MARGIN = Math.max(0.0, PurpleDrive.POLLEN_OBSTACLE_MARGIN + change); break;
				case 16: PurpleDrive.INTAKE_PUSH_DURATION_SEC = Math.max(0.1, PurpleDrive.INTAKE_PUSH_DURATION_SEC + change * 0.1); break;
				case 17: PurpleDrive.CHASE_ATTEMPT_TIMEOUT_SEC = Math.max(0.5, PurpleDrive.CHASE_ATTEMPT_TIMEOUT_SEC + change * 0.5); break;
				case 18: PurpleDrive.CHASE_TIMEOUT_COOLDOWN_SEC = Math.max(0.5, PurpleDrive.CHASE_TIMEOUT_COOLDOWN_SEC + change * 0.5); break;
				case 19: drive.setDistGate(Math.max(0.0, drive.getDistGate() + change * 5.0)); break;
			}
		}

		if (driver2.justPressed("y"))
		{
			PurpleDrive.TURN_KP = 0.02;
			PurpleDrive.DRIVE_KP = 0.03;
			PurpleDrive.DRIVE_PRED_GAIN = 0.055;
			PurpleDrive.TX_TOLERANCE = 3.0;
			PurpleDrive.STOP_DIST_IN = 14.0;
			PurpleDrive.MAX_POWER = 0.6;
			PurpleDrive.SEARCH_SPIN_POWER = 0.20;
			PurpleDrive.TX_ALIGN_THRESHOLD = 10.0;
			PurpleDrive.STABLE_TX_TOLERANCE = 5.0;
			PurpleDrive.MAX_TARGET_TX_VELOCITY = 20.0;
			PurpleDrive.STABLE_TIME_SEC = 0.10;
			PurpleDrive.REVERSE_TURN = -1.0;
			PurpleDrive.CAMERA_PITCH_DEG = 35.0;
			PurpleDrive.CAMERA_FORWARD_OFFSET_IN = 0.0;
			PurpleDrive.CAMERA_LATERAL_OFFSET_IN = 0.0;
			PurpleDrive.POLLEN_OBSTACLE_MARGIN = 4.0;
			PurpleDrive.INTAKE_PUSH_DURATION_SEC = 0.8;
			PurpleDrive.CHASE_ATTEMPT_TIMEOUT_SEC = 3.5;
			PurpleDrive.CHASE_TIMEOUT_COOLDOWN_SEC = 2.5;
			drive.setDistGate(72.0);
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
		int targetCount = LimeUtil.getTargetCount();
		boolean hasSecondBall = LimeUtil.hasSecondTarget();
		double tx = LimeUtil.getTx();
		double ty = LimeUtil.getTy();
		double dist = drive.distanceToBall(tx, ty);
		double[] targetPos = drive.getTargetFieldPosition(tx, ty);
		boolean targetInObstacle = targetPos != null && PurpleDrive.isTargetInObstacle(targetPos[0], targetPos[1]);

		double secondTx = LimeUtil.getSecondTx();
		double secondTy = LimeUtil.getSecondTy();
		double secondDist = hasSecondBall ? drive.distanceToBall(secondTx, secondTy) : 0.0;

		boolean hasSecondBallMemory = drive.hasSecondBallMemory();
		double[] secondBallPos = drive.secondBallFieldPos();
		String secondBallPosStr = (hasSecondBallMemory && secondBallPos != null)
				? String.format(Locale.US, "X: %.2f in, Y: %.2f in", secondBallPos[0], secondBallPos[1])
				: "NONE";

		DebugUtil.logAdd("=== LIME POLLEN CHASER ===");
		DebugUtil.logAdd("[MODE] " + drive.mode() + " (Hold LT/A or Toggle X)");
		DebugUtil.logAdd("[TARGET] VALID: " + hasTarget + " | COUNT: " + targetCount + " | IN OBSTACLE: " + targetInObstacle + " | TX: " + String.format(Locale.US, "%.2f deg", tx) + " | TY: " + String.format(Locale.US, "%.2f deg", ty));
		DebugUtil.logAdd("[SECOND BALL] SEEN: " + hasSecondBall + (hasSecondBall ? String.format(Locale.US, " | TX2: %.2f deg | TY2: %.2f deg | DIST2: %.2f in", secondTx, secondTy, secondDist) : ""));
		DebugUtil.logAdd("[SECOND BALL MEMORY] STORED: " + hasSecondBallMemory + " | POS: " + secondBallPosStr);
		DebugUtil.logAdd("[TARGET STABILITY] TX VEL: " + String.format(Locale.US, "%.1f deg/s", drive.txVelocity()) + " | STABLE: " + drive.targetIsStable() + " | ALIGN TOL: " + String.format(Locale.US, "%.1f deg", PurpleDrive.STABLE_TX_TOLERANCE));
		DebugUtil.logAdd("[DISTANCE] ESTIMATED: " + String.format(Locale.US, "%.2f in", dist) + " (Stop Dist: " + String.format(Locale.US, "%.1f in", PurpleDrive.STOP_DIST_IN) + " | Gate: " + String.format(Locale.US, "%.1f in", drive.getDistGate()) + ")");
		DebugUtil.logAdd("[OBSTACLES] COUNT: " + PurpleDrive.obstacles.size() + " | AVOIDANCE: " + (PurpleDrive.AVOID_OBSTACLES ? "ENABLED" : "DISABLED"));
		DebugUtil.logAdd("[INPUT] Stick Y: " + String.format(Locale.US, "%.2f", gamepad1.left_stick_y) + " | Stick X: " + String.format(Locale.US, "%.2f", gamepad1.left_stick_x));

		DebugUtil.logAdd("--- RUNTIME TUNING (Driver 2 D-Pad & Bumpers) ---");
		DebugUtil.logAdd("SELECTED: > " + TUNE_PARAM_NAMES[tuneParamIndex] + " < (Step: " + stepSize + ")");
		DebugUtil.logAdd(String.format(Locale.US, "TURN_KP: %.4f | DRIVE_KP: %.4f | PRED_GAIN: %.4f", PurpleDrive.TURN_KP, PurpleDrive.DRIVE_KP, PurpleDrive.DRIVE_PRED_GAIN));
		DebugUtil.logAdd(String.format(Locale.US, "STABLE_TOL: %.1f deg | MAX_VEL: %.1f deg/s | TIME: %.2fs", PurpleDrive.STABLE_TX_TOLERANCE, PurpleDrive.MAX_TARGET_TX_VELOCITY, PurpleDrive.STABLE_TIME_SEC));
		DebugUtil.logAdd(String.format(Locale.US, "MAX_POWER: %.2f | SEARCH_SPIN: %.2f", PurpleDrive.MAX_POWER, PurpleDrive.SEARCH_SPIN_POWER));
		DebugUtil.logAdd(String.format(Locale.US, "ALIGN_THRESH: %.1f deg | PITCH_DEG: %.1f deg | CAM OFFSETS (FWD/LAT): %.1f/%.1f in", PurpleDrive.TX_ALIGN_THRESHOLD, PurpleDrive.CAMERA_PITCH_DEG, PurpleDrive.CAMERA_FORWARD_OFFSET_IN, PurpleDrive.CAMERA_LATERAL_OFFSET_IN));
	}

	private void updatePanelsTelemetry()
	{
		Pose pose = drive.pose();

		// Render Rectangular Obstacles on Panels Field Map
		for (PurpleDrive.Obstacle obs : PurpleDrive.obstacles)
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

		// Render remembered second ball on field visualizer
		if (drive.hasSecondBallMemory())
		{
			double[] secondBallPos = drive.secondBallFieldPos();
			if (secondBallPos != null)
			{
				panelsField.setStyle(new Style("", "#FF9800", 2.0));
				panelsField.moveCursor(secondBallPos[0], secondBallPos[1]);
				panelsField.circle(3.0);
			}
		}

		panelsTelemetry.addData("Drive Mode", drive.mode());
		panelsTelemetry.addData("Target Valid", LimeUtil.hasValidTarget());
		panelsTelemetry.addData("Target Count", LimeUtil.getTargetCount());
		panelsTelemetry.addData("Second Ball Seen", LimeUtil.hasSecondTarget());
		panelsTelemetry.addData("Second Ball Tracked", drive.hasSecondBallMemory());
		if (drive.hasSecondBallMemory())
		{
			double[] pos = drive.secondBallFieldPos();
			if (pos != null)
			{
				panelsTelemetry.addData("2nd Ball Pos X", String.format(Locale.US, "%.2f in", pos[0]));
				panelsTelemetry.addData("2nd Ball Pos Y", String.format(Locale.US, "%.2f in", pos[1]));
			}
		}
		panelsTelemetry.addData("Target TX", LimeUtil.getTx());
		panelsTelemetry.addData("Target TY", LimeUtil.getTy());
		if (LimeUtil.hasSecondTarget())
		{
			panelsTelemetry.addData("Second Ball TX", LimeUtil.getSecondTx());
			panelsTelemetry.addData("Second Ball TY", LimeUtil.getSecondTy());
		}
		panelsTelemetry.addData("Obstacle Avoidance", PurpleDrive.AVOID_OBSTACLES ? "ENABLED" : "DISABLED");
		panelsTelemetry.addData("Obstacle Count", PurpleDrive.obstacles.size());
		panelsTelemetry.addData("Loop Time (ms)", getRuntime());

		panelsField.update();
		panelsTelemetry.update(telemetry);
	}
}