package org.firstinspires.ftc.teamcode.Purple.Components.Drive;

import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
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

	public enum Mode { MANUAL, FALLBACK, SNAP, PATH, CHASE, HOLD, ZEROING }
	public enum SnapType { POLLEN, NECTAR }

	public static class Obstacle
	{
		public double x, y, width, height;

		public Obstacle(double x, double y, double width, double height) {
			this.x = x; this.y = y; this.width = width; this.height = height;
		}
		public Obstacle(double x, double y, double size) { this(x, y, size, size); }

		public double getMinX() { return x - width / 2.0; }
		public double getMaxX() { return x + width / 2.0; }
		public double getMinY() { return y - height / 2.0; }
		public double getMaxY() { return y + height / 2.0; }

		public boolean contains(double px, double py) {
			return contains(px, py, 0.0);
		}

		public boolean contains(double px, double py, double margin) {
			return px >= (getMinX() - margin) && px <= (getMaxX() + margin) &&
			       py >= (getMinY() - margin) && py <= (getMaxY() + margin);
		}
	}

	public static double SNAP_RANGE = 20.0;
	public static boolean FIELD_CENTRIC = false;

	public static Pose[] POLLEN_SNAP_POINTS = {
			new Pose(65, 11, Math.toRadians(270)),
			new Pose(48, 124, Math.toRadians(90)),
			new Pose(37, 19, Math.toRadians(230)),
			new Pose(32, 122, Math.toRadians(120)),
	};

	public static Pose[] NECTAR_SNAP_POINTS = {
			new Pose(52, 11, Math.toRadians(270)),
			new Pose(65, 130, Math.toRadians(90)),
			new Pose(21.5, 24, Math.toRadians(230)),
			new Pose(39, 125, Math.toRadians(128)),
	};

	public static double TURN_KP = 0.015;
	public static double DRIVE_KP = 0.09;
	public static double DRIVE_PRED_GAIN = 0.06;
	public static double TX_TOLERANCE = 3.0;
	public static double STOP_DIST_IN = 0.0;

	public static double INTAKE_DIST = 15.0;
	public static double INTAKE_POWER = 0.6;

	public static double MAX_POWER = 0.75;
	public static double SEARCH_SPIN_POWER = 0.45;
	public static double TX_ALIGN_THRESHOLD = 10.0;
	public static double REVERSE_TURN = -1.0;

	public static double CAMERA_HEIGHT_IN = 8.75;
	public static double TARGET_HEIGHT_IN = 1.8;
	public static double CAMERA_PITCH_DEG = 35.0;
	public static boolean AUTO_INTAKE = true;
	public static int PIPELINE_INDEX = 1;

	public static boolean AVOID_OBSTACLES = true;
	public static double AVOID_SAFETY_MARGIN = 4.0;
	public static double AVOID_GAIN = 2.0;
	public static double AVOID_TANGENT_GAIN = 1.0;
	public static double ROBOT_RADIUS = 9.0;
	public static double POLLEN_OBSTACLE_MARGIN = 0.0;

	public static List<Obstacle> obstacles = new ArrayList<>(List.of(
			new Obstacle(46.5, 72, 10, 45),
			new Obstacle(109, 71.5, 80, 142),
			new Obstacle(2, 49, 10, 10),
			new Obstacle(48.5, 142, 10, 10)
	));

	public static void setAvoidance(boolean enabled) {
		AVOID_OBSTACLES = enabled;
	}

	public static void toggleAvoidance() {
		AVOID_OBSTACLES = !AVOID_OBSTACLES;
	}

	public static boolean isTargetInObstacle(double px, double py) {
		return isTargetInObstacle(px, py, POLLEN_OBSTACLE_MARGIN);
	}

	public static boolean isTargetInObstacle(double px, double py, double margin) {
		if (!AVOID_OBSTACLES || obstacles == null || obstacles.isEmpty()) {
			return false;
		}
		for (Obstacle obs : obstacles) {
			if (obs.contains(px, py, margin)) {
				return true;
			}
		}
		return false;
	}

	public double[] getTargetFieldPosition(double tx, double ty) {
		Pose p = follower.pose();
		if (p == null) return null;
		double dist = distanceToBall(ty);
		double heading = p.heading();
		double targetAngle = heading - Math.toRadians(tx);
		double targetX = p.x() + dist * Math.cos(targetAngle);
		double targetY = p.y() + dist * Math.sin(targetAngle);
		return new double[]{ targetX, targetY };
	}

	public final Follower follower;
	public final MotorConfig fr, fl, br, bl;
	public final Vaccum vaccum;

	private PurplePathing pathManager;

	private Mode mode = Mode.MANUAL;
	private boolean fallback = false;

	private double inputForward, inputStrafe, inputTurn;

	private Pose activeSnapPoint;
	private SnapType activeSnapType;
	private boolean wasSnapArrived;

	private final ElapsedTime runtime = new ElapsedTime();
	private double lastSeenTime = -10.0;
	private double lastTx = 0.0;
	private double lastDist = 0.0;
	private double lastUpdateTime = 0.0;
	private double txVelocity = 0.0;
	private double distVelocity = 0.0;
	private double lastTurn = 0.0;
	private double lastForward = 0.0;

	private Pose zeroOrigin;

	public PurpleDrive(HardwareMap hardwareMap, Vaccum vaccum)
	{
		this.follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
		this.vaccum = vaccum;

		this.fr = new MotorConfig.Builder(hardwareMap, Names.FRONTRIGHT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).build();
		this.fl = new MotorConfig.Builder(hardwareMap, Names.FRONTLEFT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).inverted().build();
		this.br = new MotorConfig.Builder(hardwareMap, Names.BACKRIGHT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).build();
		this.bl = new MotorConfig.Builder(hardwareMap, Names.BACKLEFT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).inverted().build();

		PurpleMemory.initialize(hardwareMap, follower);
		runtime.reset();
	}

	public static void startLime(HardwareMap hardwareMap, int pipelineIndex) {
		LimeUtil.start(hardwareMap, 100);
		LimeUtil.setPipeline(pipelineIndex);
	}

	public void destroy() {
		follower.stop();
		if (vaccum != null) vaccum.stop();
		LimeUtil.stop();
	}

	public Mode mode() { return mode; }
	public Pose pose() { return follower.pose(); }
	public boolean isFallback() { return fallback || mode == Mode.FALLBACK; }
	public boolean isSnapActive() { return mode == Mode.SNAP; }
	public boolean wasSnapArrived() { return wasSnapArrived; }
	public Pose activeSnapPoint() { return activeSnapPoint; }
	public SnapType activeSnapType() { return activeSnapType; }
	public boolean isFollowing() { return follower.following(); }
	public PurplePathing pathManager() { return pathManager; }
	public double lastTx() { return lastTx; }
	public double lastDist() { return lastDist; }
	public double txVelocity() { return txVelocity; }
	public double distVelocity() { return distVelocity; }

	public void setInputs(double forward, double strafe, double turn) {
		this.inputForward = forward;
		this.inputStrafe = strafe;
		this.inputTurn = turn;
	}

	public void manual() { mode = Mode.MANUAL; }
	public void holdAt(Pose pose) { follower.hold(pose); mode = Mode.HOLD; }
	public void stop() { follower.stop(); mode = Mode.HOLD; }

	public void setFallback(boolean f) {
		this.fallback = f;
		if (f) mode = Mode.FALLBACK;
		else if (mode == Mode.FALLBACK) mode = Mode.MANUAL;
	}

	public void zeroAt(Pose origin) {
		zeroOrigin = origin;
		activeSnapPoint = null;
		activeSnapType = null;
		wasSnapArrived = false;
		follower.stop();
		follower.setPose(origin);
		follower.hold(origin);
		mode = Mode.ZEROING;
	}

	public boolean snapNearest(SnapType type) {
		Pose current = follower.pose();
		if (current == null) return false;
		Pose[] points = (type == SnapType.POLLEN) ? POLLEN_SNAP_POINTS : NECTAR_SNAP_POINTS;
		Pose best = null;
		double bestDist = Double.MAX_VALUE;
		for (Pose p : points) {
			double dx = p.x() - current.x();
			double dy = p.y() - current.y();
			double d = Math.sqrt(dx * dx + dy * dy);
			if (d <= SNAP_RANGE && d < bestDist) { bestDist = d; best = p; }
		}
		if (best == null) return false;
		follower.hold(best);
		activeSnapPoint = best;
		activeSnapType = type;
		wasSnapArrived = false;
		mode = Mode.SNAP;
		return true;
	}

	public void cancelSnap() {
		follower.stop();
		activeSnapPoint = null;
		activeSnapType = null;
		wasSnapArrived = false;
		mode = Mode.MANUAL;
	}

	public void chasePollen() {
		lastSeenTime = -10.0; lastUpdateTime = 0.0; lastTx = 0.0; lastDist = 0.0;
		txVelocity = 0.0; distVelocity = 0.0; lastTurn = 0.0; lastForward = 0.0;
		mode = Mode.CHASE;
	}

	public void chaseOn() { if (mode != Mode.CHASE) chasePollen(); }
	public void chaseOff() {
		if (mode != Mode.CHASE) return;
		if (pathManager != null) mode = Mode.PATH;
		else mode = Mode.MANUAL;
	}
	public void setChase(boolean chasing) { if (chasing) chaseOn(); else chaseOff(); }
	public void toggleChase() { setChase(!isChasing()); }
	public boolean isChasing() { return mode == Mode.CHASE; }

	public void startPath(PurpleChain chain, boolean holdEnd, Runnable onComplete) {
		if (pathManager == null) pathManager = new PurplePathing(follower);
		pathManager.startChain(chain, holdEnd, onComplete);
		mode = Mode.PATH;
	}

	public void savePose() {
		if (PurpleMemory.Instance == null || PurpleMemory.Instance.persist() == null) return;
		Pose p = follower.pose();
		if (p == null) return;
		Map<String, String> values = new HashMap<>();
		values.put("PrevX", String.valueOf(p.x()));
		values.put("PrevY", String.valueOf(p.y()));
		values.put("PrevHeading", String.valueOf(Math.toDegrees(p.heading())));
		PurpleMemory.Instance.persist().setAll(values);
	}

	public void restorePose(Pose fallbackPose) {
		try {
			Pose p = new Pose(
					Double.parseDouble(PurpleMemory.Instance.persist().get("PrevX", "0")),
					Double.parseDouble(PurpleMemory.Instance.persist().get("PrevY", "0")),
					Math.toRadians(Double.parseDouble(PurpleMemory.Instance.persist().get("PrevHeading", "0")))
			);
			follower.setPose(p);
		} catch (Exception e) {
			follower.setPose(fallbackPose);
		}
	}

	public void setPose(Pose p) { follower.setPose(p); }

	public void update() {
		if (vaccum != null) vaccum.update();

		switch (mode) {
			case MANUAL:   doManual();   break;
			case FALLBACK: doFallback(); break;
			case SNAP:     doSnap();     break;
			case CHASE:    doChase();    break;
			case PATH:     if (pathManager != null) pathManager.update(); break;
			case ZEROING:  if (zeroOrigin != null) follower.hold(zeroOrigin); break;
			case HOLD:
			default:       break;
		}

		if (!fallback && mode != Mode.FALLBACK && mode != Mode.PATH) {
			follower.update();
		}
	}

	private void doManual() {
		double forward = inputForward * Constants.DRIVE_POWER_SCALE;
		double strafe = inputStrafe * Constants.DRIVE_POWER_SCALE;
		double turn = inputTurn * Constants.DRIVE_POWER_SCALE;

		if (FIELD_CENTRIC) {
			Pose p = follower.pose();
			if (p != null) {
				double h = p.heading();
				double fcF = forward * Math.cos(h) + strafe * Math.sin(h);
				double fcS = -forward * Math.sin(h) + strafe * Math.cos(h);
				forward = fcF;
				strafe = fcS;
			}
		}
		drive(forward, strafe, turn);
	}

	private void doFallback() {
		drive(
				inputForward * Constants.DRIVE_POWER_SCALE,
				inputStrafe * Constants.DRIVE_POWER_SCALE,
				inputTurn * Constants.DRIVE_POWER_SCALE
		);
	}

	private void doSnap() { wasSnapArrived = !follower.isBusy(); }

	private void doChase() {
		double now = runtime.seconds();
		boolean hasTarget = LimeUtil.hasValidTarget();
		LLResult result = hasTarget ? LimeUtil.getResult() : null;
		boolean valid = result != null && result.isValid();

		double selectedTx = 0.0;
		double selectedTy = 0.0;
		boolean targetFound = false;

		if (valid) {
			double primaryTx = result.getTx();
			double primaryTy = result.getTy();
			double[] primaryPos = getTargetFieldPosition(primaryTx, primaryTy);

			if (primaryPos != null && !isTargetInObstacle(primaryPos[0], primaryPos[1])) {
				selectedTx = primaryTx;
				selectedTy = primaryTy;
				targetFound = true;
			} else {
				// Primary target is inside an obstacle. Check secondary color results if available.
				List<LLResultTypes.ColorResult> colorResults = result.getColorResults();
				if (colorResults != null) {
					for (LLResultTypes.ColorResult cr : colorResults) {
						double cTx = cr.getTargetXDegrees();
						double cTy = cr.getTargetYDegrees();
						double[] cPos = getTargetFieldPosition(cTx, cTy);
						if (cPos != null && !isTargetInObstacle(cPos[0], cPos[1])) {
							selectedTx = cTx;
							selectedTy = cTy;
							targetFound = true;
							break;
						}
					}
				}
			}

			// If Limelight detected a target but it is inside an obstacle, stop seeking it immediately.
			if (!targetFound) {
				lastSeenTime = -10.0;
				lastForward = 0.0;
				lastTurn = 0.0;
				txVelocity = 0.0;
				distVelocity = 0.0;
			}
		}

		if (targetFound) {
			lastSeenTime = now;
			double rawDist = distanceToBall(selectedTy);
			double dt = lastUpdateTime > 0.0 ? Math.max(0.01, now - lastUpdateTime) : 0.02;
			double alpha = 0.35;
			double txF = lastUpdateTime > 0.0 ? (alpha * selectedTx + (1.0 - alpha) * lastTx) : selectedTx;
			double dF = lastUpdateTime > 0.0 ? (alpha * rawDist + (1.0 - alpha) * lastDist) : rawDist;

			txVelocity = (txF - lastTx) / dt;
			distVelocity = (dF - lastDist) / dt;

			lastTx = txF;
			lastDist = dF;
			lastUpdateTime = now;

			double turn = clip(txF * TURN_KP * REVERSE_TURN);

			// Math.max ensures the error is never negative (which would reverse the robot)
			double distErr = Math.max(0.0, dF - STOP_DIST_IN);
			double align = MathUtil.clamp(1.0 - (Math.abs(txF) / 30.0), 0.15, 1.0);
			double forward = clip(distErr * DRIVE_KP * align);

			// If we are close enough to intake, force a minimum forward power to push into the pollen
			if (dF <= INTAKE_DIST && Math.abs(txF) < TX_ALIGN_THRESHOLD) {
				forward = clip(Math.max(forward, INTAKE_POWER));
				if (AUTO_INTAKE) {
					vaccum.setPower(1.0);
				}
			} else if (AUTO_INTAKE) {
				vaccum.setPower(0.0);
			}

			lastTurn = turn;
			lastForward = forward;
			drive(forward, 0.0, turn);

		} else {
			double lostFor = now - lastSeenTime;
			if (lostFor <= 1.5) {
				double decay = Math.max(0.0, 1.0 - (lostFor / 1.5));
				double pTurn = clip(lastTurn + (txVelocity * 0.005 * REVERSE_TURN));

				// If the pollen shoots towards us, distVelocity becomes negative.
				// We clamp it to 0.0 so it doesn't subtract from our forward power and reverse the robot.
				double safeDistVel = Math.max(0.0, distVelocity);
				double pFwd = clip(Math.max(0.0, lastForward) + (safeDistVel * DRIVE_PRED_GAIN));

				// If we lost it while very close, keep pushing forward to intake
				if (lastDist <= INTAKE_DIST) {
					pFwd = clip(Math.max(pFwd, INTAKE_POWER));
				}

				drive(pFwd * decay, 0.0, pTurn * decay);
			} else {
				drive(0.0, 0.0, SEARCH_SPIN_POWER);
				if (AUTO_INTAKE) vaccum.setPower(0.0);
			}
		}
	}

	private void drive(double forward, double strafe, double turn) {
		if (fallback || mode == Mode.FALLBACK) {
			double[] safe = applyObstacleAvoidance(forward, strafe);
			double f = safe[0];
			double s = safe[1];

			double sDir = -s;
			double tDir = -turn;

			fl.setPower(f + sDir + tDir);
			fr.setPower(f - sDir - tDir);
			bl.setPower(f - sDir + tDir);
			br.setPower(f + sDir - tDir);
		} else {
			ManualDrive.driveOrHold(follower, forward, strafe, turn);
		}
	}

	public double[] applyObstacleAvoidance(double forward, double strafe) {
		Pose p = follower.pose();
		if (p == null) return new double[]{ forward, strafe };
		return applyObstacleAvoidanceStatic(forward, strafe, p, MAX_POWER);
	}

	public static double[] applyObstacleAvoidanceStatic(
			double forward, double strafe, Pose pose, double maxPower)
	{
		if (!AVOID_OBSTACLES || obstacles.isEmpty() || pose == null) {
			return new double[]{ forward, strafe };
		}

		double rx = pose.x();
		double ry = pose.y();
		double heading = pose.heading();
		double cosH = Math.cos(heading);
		double sinH = Math.sin(heading);

		double origCmdFx = forward * cosH - strafe * sinH;
		double origCmdFy = forward * sinH + strafe * cosH;
		double cmdFx = origCmdFx;
		double cmdFy = origCmdFy;

		double repX = 0.0;
		double repY = 0.0;
		double tanX = 0.0;
		double tanY = 0.0;
		double avoidR = ROBOT_RADIUS + AVOID_SAFETY_MARGIN;

		for (Obstacle obs : obstacles) {
			double hw = obs.width / 2.0;
			double hh = obs.height / 2.0;
			double cx = MathUtil.clamp(rx, obs.x - hw, obs.x + hw);
			double cy = MathUtil.clamp(ry, obs.y - hh, obs.y + hh);
			double vx = rx - cx;
			double vy = ry - cy;
			double dist = Math.hypot(vx, vy);

			if (dist < avoidR) {
				double nx, ny;
				if (dist > 0.001) { nx = vx / dist; ny = vy / dist; }
				else {
					double dx = rx - obs.x;
					double dy = ry - obs.y;
					double d = Math.hypot(dx, dy);
					if (d > 0.001) { nx = dx / d; ny = dy / d; }
					else { nx = cosH; ny = sinH; }
					dist = 0.001;
				}

				double dot = cmdFx * nx + cmdFy * ny;
				if (dot < 0.0) {
					cmdFx -= dot * nx;
					cmdFy -= dot * ny;
				}

				double t1x = -ny;
				double t1y = nx;
				double t2x = ny;
				double t2y = -nx;

				double dot_t = origCmdFx * t1x + origCmdFy * t1y;
				double tx, ty;
				if (Math.abs(dot_t) > 1e-4) {
					if (dot_t > 0) { tx = t1x; ty = t1y; }
					else { tx = t2x; ty = t2y; }
				} else {
					double centerDot = (rx - obs.x) * t1x + (ry - obs.y) * t1y;
					if (centerDot >= 0) { tx = t1x; ty = t1y; }
					else { tx = t2x; ty = t2y; }
				}

				double pen = avoidR - dist;
				double norm = pen / avoidR;
				double str = AVOID_GAIN * (norm * norm);
				repX += nx * str;
				repY += ny * str;
				tanX += tx * (AVOID_TANGENT_GAIN * str);
				tanY += ty * (AVOID_TANGENT_GAIN * str);
			}
		}

		cmdFx += repX + tanX;
		cmdFy += repY + tanY;

		double adjF = cmdFx * cosH + cmdFy * sinH;
		double adjS = -cmdFx * sinH + cmdFy * cosH;

		adjF = MathUtil.clamp(adjF, -maxPower, maxPower);
		adjS = MathUtil.clamp(adjS, -maxPower, maxPower);

		return new double[]{ adjF, adjS };
	}

	private double clip(double v) { return Math.max(-MAX_POWER, Math.min(MAX_POWER, v)); }

	public double distanceToBall(double ty) {
		double dH = CAMERA_HEIGHT_IN - TARGET_HEIGHT_IN;
		double ang = Math.toRadians(CAMERA_PITCH_DEG - ty);
		if (Math.tan(ang) <= 0.0) return 0.0;
		return dH / Math.tan(ang);
	}
}