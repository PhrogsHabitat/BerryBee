package org.firstinspires.ftc.teamcode.Purple.Components.Drive;

import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Purple.Components.Lime.LimeUtil;
import org.firstinspires.ftc.teamcode.Purple.Components.Motors.MotorConfig;
import org.firstinspires.ftc.teamcode.Purple.Components.Vaccum.Vaccum;
import org.firstinspires.ftc.teamcode.Purple.Constants;
import org.firstinspires.ftc.teamcode.Purple.Names;
import org.firstinspires.ftc.teamcode.Purple.Memory.PurpleMemory;
import org.firstinspires.ftc.teamcode.Purple.Pathing.PurpleChain;
import org.firstinspires.ftc.teamcode.Purple.Pathing.PurplePathing;
import org.firstinspires.ftc.teamcode.Purple.Utils.MathUtil;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

@Configurable
public class PurpleDrive
{

	// Modes and types
	public enum Mode
	{
		MANUAL, FALLBACK, SNAP, PATH, CHASE, HOLD, ZEROING
	}

	public enum SnapType
	{
		POLLEN, NECTAR
	}

	public static class Obstacle
	{
		public double x;
		public double y;
		public double width;
		public double height;

		public Obstacle(double x, double y, double width, double height)
		{
			this.x = x;
			this.y = y;
			this.width = width;
			this.height = height;
		}

		public Obstacle(double x, double y, double size)
		{
			this(x, y, size, size);
		}

		public double getMinX()
		{
			return x - width / 2.0;
		}

		public double getMaxX()
		{
			return x + width / 2.0;
		}

		public double getMinY()
		{
			return y - height / 2.0;
		}

		public double getMaxY()
		{
			return y + height / 2.0;
		}
	}

	// Snap config
	public static double SNAP_RANGE = 20.0;
	public static boolean FIELD_CENTRIC = false;

	public static Pose[] POLLEN_SNAP_POINTS =
			{
					// Behind
					new Pose(65, 11, Math.toRadians(270)),

					// In Front
					new Pose(48, 124, Math.toRadians(90)),

					// Behind Diagonal
					new Pose(37, 19, Math.toRadians(230)),

					// In Front Diagonal
					new Pose(32, 122, Math.toRadians(120)),
			};

	public static Pose[] NECTAR_SNAP_POINTS =
			{
					// Behind
					new Pose(52, 11, Math.toRadians(270)),

					// In Front
					new Pose(65, 130, Math.toRadians(90)),

					// Behind Diagonal
					new Pose(21.5, 24, Math.toRadians(230)),

					// In Front Diagonal
					new Pose(39, 125, Math.toRadians(128)),
			};

	// Chase config
	public static double TURN_KP = 0.015;
	public static double DRIVE_KP = 0.09;
	public static double DRIVE_PRED_GAIN = 0.06;
	public static double TX_TOLERANCE = 3.0;
	public static double STOP_DIST_IN = 4.0;
	public static double MAX_POWER = 1.0;
	public static double SEARCH_SPIN_POWER = 0.20;
	public static double TX_ALIGN_THRESHOLD = 10.0;
	public static double REVERSE_TURN = -1.0;

	public static double CAMERA_HEIGHT_IN = 6.0;
	public static double TARGET_HEIGHT_IN = 1.8;
	public static double CAMERA_PITCH_DEG = 45.0;
	public static boolean AUTO_INTAKE = false;
	public static int PIPELINE_INDEX = 1;

	// Obstacle avoidance config
	public static boolean AVOID_OBSTACLES = true;
	public static double AVOID_SAFETY_MARGIN = 4.0;
	public static double AVOID_GAIN = 0.9;
	public static double ROBOT_RADIUS = 9.0;

	public static List<Obstacle> obstacles = new ArrayList<>(List.of(
			// Barriers
			new Obstacle(46.5, 72, 10, 45),
			new Obstacle(109, 71.5, 80, 142),

			// Flowers
			new Obstacle(2, 49, 10, 10),
			new Obstacle(48.5, 142, 10, 10)

	));

	// Hardware
	public final Follower follower;
	public final MotorConfig fr;
	public final MotorConfig fl;
	public final MotorConfig br;
	public final MotorConfig bl;
	public final Vaccum vaccum;

	private PurplePathing pathManager;

	// Mode state
	private Mode mode = Mode.MANUAL;
	private boolean fallback = false;

	// Inputs (driveOrHold convention: forward+, strafe-left+, turn-ccw-)
	private double inputForward;
	private double inputStrafe;
	private double inputTurn;

	// Snap state
	private Pose activeSnapPoint;
	private SnapType activeSnapType;
	private boolean wasSnapArrived;

	// Chase state
	private final ElapsedTime runtime = new ElapsedTime();
	private double lastSeenTime = -10.0;
	private double lastTx = 0.0;
	private double lastDist = 0.0;
	private double lastUpdateTime = 0.0;
	private double txVelocity = 0.0;
	private double distVelocity = 0.0;
	private double lastTurn = 0.0;
	private double lastForward = 0.0;
	private boolean chaseComplete = false;

	// Zeroing state
	private Pose zeroOrigin;

	public PurpleDrive(HardwareMap hardwareMap, Vaccum vaccum)
	{
		this.follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
		this.vaccum = vaccum;

		this.fr = new MotorConfig.Builder(hardwareMap, Names.FRONTRIGHT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE)
				.build();
		this.fl = new MotorConfig.Builder(hardwareMap, Names.FRONTLEFT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE)
				.inverted()
				.build();
		this.br = new MotorConfig.Builder(hardwareMap, Names.BACKRIGHT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE)
				.build();
		this.bl = new MotorConfig.Builder(hardwareMap, Names.BACKLEFT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE)
				.inverted()
				.build();

		PurpleMemory.initialize(hardwareMap, follower);
		runtime.reset();
	}

	public static void startLime(HardwareMap hardwareMap, int pipelineIndex)
	{
		LimeUtil.start(hardwareMap, 100);
		LimeUtil.setPipeline(pipelineIndex);
	}

	public void destroy()
	{
		follower.stop();
		if (vaccum != null)
		{
			vaccum.stop();
		}
		LimeUtil.stop();
	}

	// Accessors
	public Mode mode()
	{
		return mode;
	}

	public Pose pose()
	{
		return follower.pose();
	}

	public boolean isFallback()
	{
		return fallback || mode == Mode.FALLBACK;
	}

	public boolean isSnapActive()
	{
		return mode == Mode.SNAP;
	}

	public boolean wasSnapArrived()
	{
		return wasSnapArrived;
	}

	public Pose activeSnapPoint()
	{
		return activeSnapPoint;
	}

	public SnapType activeSnapType()
	{
		return activeSnapType;
	}

	public boolean isChaseComplete()
	{
		return chaseComplete;
	}

	public boolean isFollowing()
	{
		return follower.following();
	}

	public PurplePathing pathManager()
	{
		return pathManager;
	}

	public double lastTx()
	{
		return lastTx;
	}

	public double lastDist()
	{
		return lastDist;
	}

	public double txVelocity()
	{
		return txVelocity;
	}

	public double distVelocity()
	{
		return distVelocity;
	}

	// Inputs
	public void setInputs(double forward, double strafe, double turn)
	{
		this.inputForward = forward;
		this.inputStrafe = strafe;
		this.inputTurn = turn;
	}

	// Mode switches
	public void manual()
	{
		mode = Mode.MANUAL;
	}

	public void holdAt(Pose pose)
	{
		follower.hold(pose);
		mode = Mode.HOLD;
	}

	public void stop()
	{
		follower.stop();
		mode = Mode.HOLD;
	}

	public void setFallback(boolean f)
	{
		this.fallback = f;
		if (f)
		{
			mode = Mode.FALLBACK;
		}
		else if (mode == Mode.FALLBACK)
		{
			mode = Mode.MANUAL;
		}
	}

	public void zeroAt(Pose origin)
	{
		zeroOrigin = origin;
		activeSnapPoint = null;
		activeSnapType = null;
		wasSnapArrived = false;
		follower.stop();
		follower.setPose(origin);
		follower.hold(origin);
		mode = Mode.ZEROING;
	}

	public boolean snapNearest(SnapType type)
	{
		Pose current = follower.pose();
		if (current == null)
		{
			return false;
		}

		Pose[] points = (type == SnapType.POLLEN) ? POLLEN_SNAP_POINTS : NECTAR_SNAP_POINTS;
		Pose best = null;
		double bestDist = Double.MAX_VALUE;

		for (Pose p : points)
		{
			double dx = p.x() - current.x();
			double dy = p.y() - current.y();
			double d = Math.sqrt(dx * dx + dy * dy);

			if (d <= SNAP_RANGE && d < bestDist)
			{
				bestDist = d;
				best = p;
			}
		}

		if (best == null)
		{
			return false;
		}

		follower.hold(best);
		activeSnapPoint = best;
		activeSnapType = type;
		wasSnapArrived = false;
		mode = Mode.SNAP;
		return true;
	}

	public void cancelSnap()
	{
		follower.stop();
		activeSnapPoint = null;
		activeSnapType = null;
		wasSnapArrived = false;
		mode = Mode.MANUAL;
	}

	public void chasePollen()
	{
		lastSeenTime = -10.0;
		lastUpdateTime = 0.0;
		lastTx = 0.0;
		lastDist = 0.0;
		txVelocity = 0.0;
		distVelocity = 0.0;
		lastTurn = 0.0;
		lastForward = 0.0;
		chaseComplete = false;
		mode = Mode.CHASE;
	}

	public void startPath(PurpleChain chain, boolean reset, Runnable onComplete)
	{
		if (pathManager == null)
		{
			pathManager = new PurplePathing(follower);
		}
		pathManager.startChain(chain, reset, onComplete);
		mode = Mode.PATH;
	}

	// Pose persistence
	public void savePose()
	{
		if (PurpleMemory.Instance == null || PurpleMemory.Instance.persist() == null)
		{
			return;
		}

		Pose p = follower.pose();
		if (p == null)
		{
			return;
		}

		// Batched so X/Y/Heading are written in a single atomic transaction.
		Map<String, String> values = new HashMap<>();
		values.put("PrevX", String.valueOf(p.x()));
		values.put("PrevY", String.valueOf(p.y()));
		values.put("PrevHeading", String.valueOf(Math.toDegrees(p.heading())));
		PurpleMemory.Instance.persist().setAll(values);
	}

	public void restorePose(Pose fallbackPose)
	{
		try
		{
			Pose p = new Pose(
					Double.parseDouble(PurpleMemory.Instance.persist().get("PrevX", "0")),
					Double.parseDouble(PurpleMemory.Instance.persist().get("PrevY", "0")),
					Math.toRadians(Double.parseDouble(PurpleMemory.Instance.persist().get("PrevHeading", "0")))
			);
			follower.setPose(p);
		}
		catch (Exception e)
		{
			follower.setPose(fallbackPose);
		}
	}

	public void setPose(Pose p)
	{
		follower.setPose(p);
	}

	// Main update
	public void update()
	{
		if (vaccum != null)
		{
			vaccum.update();
		}

		switch (mode)
		{
			case MANUAL:
				doManual();
				break;
			case FALLBACK:
				doFallback();
				break;
			case SNAP:
				doSnap();
				break;
			case CHASE:
				doChase();
				break;
			case PATH:
				if (pathManager != null)
				{
					pathManager.update();
				}
				break;
			case ZEROING:
				if (zeroOrigin != null)
				{
					follower.hold(zeroOrigin);
				}
				break;
			case HOLD:
			default:
				break;
		}

		if (!fallback && mode != Mode.FALLBACK)
		{
			follower.update();
		}
	}

	private void doManual()
	{
		double forward = inputForward * Constants.DRIVE_POWER_SCALE;
		double strafe = inputStrafe * Constants.DRIVE_POWER_SCALE;
		double turn = inputTurn * Constants.DRIVE_POWER_SCALE;

		if (FIELD_CENTRIC)
		{
			Pose p = follower.pose();
			if (p != null)
			{
				double h = p.heading();
				double fcF = forward * Math.cos(h) + strafe * Math.sin(h);
				double fcS = -forward * Math.sin(h) + strafe * Math.cos(h);
				forward = fcF;
				strafe = fcS;
			}
		}

		drive(forward, strafe, turn);
	}

	private void doFallback()
	{
		drive(
				inputForward * Constants.DRIVE_POWER_SCALE,
				inputStrafe * Constants.DRIVE_POWER_SCALE,
				inputTurn * Constants.DRIVE_POWER_SCALE
		);
	}

	private void doSnap()
	{
		wasSnapArrived = !follower.isBusy();
	}

	private void doChase()
	{
		double now = runtime.seconds();
		boolean hasTarget = LimeUtil.hasValidTarget();
		LLResult result = hasTarget ? LimeUtil.getResult() : null;
		boolean valid = result != null && result.isValid();

		if (valid)
		{
			lastSeenTime = now;

			double tx = result.getTx();
			double ty = result.getTy();
			double rawDist = distanceToBall(ty);

			double dt = lastUpdateTime > 0.0 ? Math.max(0.01, now - lastUpdateTime) : 0.02;

			// Low-pass filter on tx / dist to reduce camera noise
			double alpha = 0.35;
			double txF = lastUpdateTime > 0.0 ? (alpha * tx + (1.0 - alpha) * lastTx) : tx;
			double dF = lastUpdateTime > 0.0 ? (alpha * rawDist + (1.0 - alpha) * lastDist) : rawDist;

			txVelocity = (txF - lastTx) / dt;
			distVelocity = (dF - lastDist) / dt;

			lastTx = txF;
			lastDist = dF;
			lastUpdateTime = now;

			double turn = clip(txF * TURN_KP * REVERSE_TURN);

			double distErr = dF - STOP_DIST_IN;
			double align = MathUtil.clamp(1.0 - (Math.abs(txF) / 30.0), 0.15, 1.0);
			double forward = clip(distErr * DRIVE_KP * align);

			lastTurn = turn;
			lastForward = forward;

			drive(forward, 0.0, turn);

			chaseComplete = Math.abs(txF) < TX_TOLERANCE && Math.abs(distErr) <= 2.0;

			if (AUTO_INTAKE && dF <= STOP_DIST_IN + 4.0 && Math.abs(txF) < TX_ALIGN_THRESHOLD)
			{
				vaccum.setPower(1.0);
			}
		}
		else
		{
			double lostFor = now - lastSeenTime;

			if (lostFor <= 1.5)
			{
				double decay = Math.max(0.0, 1.0 - (lostFor / 1.5));
				double pTurn = clip(lastTurn + (txVelocity * 0.005 * REVERSE_TURN));
				double pFwd = clip(Math.max(0.0, lastForward) + (distVelocity * DRIVE_PRED_GAIN));
				drive(pFwd * decay, 0.0, pTurn * decay);
			}
			else
			{
				drive(0.0, 0.0, SEARCH_SPIN_POWER);
			}

			chaseComplete = false;
		}
	}

	private void drive(double forward, double strafe, double turn)
	{
		double[] safe = applyObstacleAvoidance(forward, strafe);
		double f = safe[0];
		double s = safe[1];

		if (fallback || mode == Mode.FALLBACK)
		{
			double sDir = -s;
			double tDir = -turn;

			fl.setPower(f + sDir + tDir);
			fr.setPower(f - sDir - tDir);
			bl.setPower(f - sDir + tDir);
			br.setPower(f + sDir - tDir);
		}
		else
		{
			ManualDrive.driveOrHold(follower, f, s, turn);
		}
	}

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

		// Convert robot frame to field frame
		double cmdFx = forward * cosH - strafe * sinH;
		double cmdFy = forward * sinH + strafe * cosH;

		double repX = 0.0;
		double repY = 0.0;

		double avoidR = ROBOT_RADIUS + AVOID_SAFETY_MARGIN;

		for (Obstacle obs : obstacles)
		{
			double hw = obs.width / 2.0;
			double hh = obs.height / 2.0;
			double cx = MathUtil.clamp(rx, obs.x - hw, obs.x + hw);
			double cy = MathUtil.clamp(ry, obs.y - hh, obs.y + hh);

			double vx = rx - cx;
			double vy = ry - cy;
			double dist = Math.hypot(vx, vy);

			if (dist < avoidR)
			{
				double nx;
				double ny;

				if (dist > 0.001)
				{
					nx = vx / dist;
					ny = vy / dist;
				}
				else
				{
					double dx = rx - obs.x;
					double dy = ry - obs.y;
					double d = Math.hypot(dx, dy);

					if (d > 0.001)
					{
						nx = dx / d;
						ny = dy / d;
					}
					else
					{
						nx = cosH;
						ny = sinH;
					}
					dist = 0.001;
				}

				double dot = cmdFx * nx + cmdFy * ny;
				if (dot < 0.0)
				{
					cmdFx -= dot * nx;
					cmdFy -= dot * ny;
				}

				double pen = avoidR - dist;
				double norm = pen / avoidR;
				double str = AVOID_GAIN * (norm * norm);

				repX += nx * str;
				repY += ny * str;
			}
		}

		cmdFx += repX;
		cmdFy += repY;

		// Convert back to robot frame
		double adjF = cmdFx * cosH + cmdFy * sinH;
		double adjS = -cmdFx * sinH + cmdFy * cosH;

		adjF = MathUtil.clamp(adjF, -MAX_POWER, MAX_POWER);
		adjS = MathUtil.clamp(adjS, -MAX_POWER, MAX_POWER);

		return new double[]{ adjF, adjS };
	}

	private double clip(double v)
	{
		return Math.max(-MAX_POWER, Math.min(MAX_POWER, v));
	}

	public double distanceToBall(double ty)
	{
		double dH = CAMERA_HEIGHT_IN - TARGET_HEIGHT_IN;
		double ang = Math.toRadians(CAMERA_PITCH_DEG - ty);

		if (Math.tan(ang) <= 0.0)
		{
			return 0.0;
		}

		return dH / Math.tan(ang);
	}
}