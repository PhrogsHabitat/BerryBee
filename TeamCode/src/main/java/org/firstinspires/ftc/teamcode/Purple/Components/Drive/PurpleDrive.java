package org.firstinspires.ftc.teamcode.Purple.Components.Drive;

import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Purple.Components.Lime.LimeUtil;
import org.firstinspires.ftc.teamcode.Purple.Components.Motors.MotorConfig;
import org.firstinspires.ftc.teamcode.Purple.Components.Vaccum.Vaccum;
import org.firstinspires.ftc.teamcode.Purple.Constants;
import org.firstinspires.ftc.teamcode.Purple.Names;
import org.firstinspires.ftc.teamcode.Purple.Memory.PurpleMemory;
import org.firstinspires.ftc.teamcode.Purple.Pathing.PurpleChain;
import org.firstinspires.ftc.teamcode.Purple.Pathing.MarrowPathPlanner;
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

	public static double MAX_POWER = 0.9;
	public static double SEARCH_SPIN_POWER = 0.6;
	public static double TX_ALIGN_THRESHOLD = 10.0;
	public static double STABLE_TX_TOLERANCE = 5.0;
	public static double MAX_TARGET_TX_VELOCITY = 25.0;
	public static double STABLE_TIME_SEC = 0.10;
	public static double REVERSE_TURN = -1.0;

	public static double CAMERA_HEIGHT_IN = 8.5;
	public static double TARGET_HEIGHT_IN = 2.8;
	public static double CAMERA_PITCH_DEG = 35.0;
	public static double CAMERA_FORWARD_OFFSET_IN = 0.0;
	public static double CAMERA_LATERAL_OFFSET_IN = 0.0;
	public static boolean AUTO_INTAKE = true;
	public static int PIPELINE_INDEX = 1;

	public static double INTAKE_PUSH_DURATION_SEC = 0.8;
	public static double CHASE_ATTEMPT_TIMEOUT_SEC = 3.5;
	public static double CHASE_TIMEOUT_COOLDOWN_SEC = 2.5;
	public static double CHASE_DISTANCE_GATE_IN = 72.0;

	public double[] getTargetFieldPosition(double tx, double ty) {
		Pose p = follower.pose();
		if (p == null) return null;

		double dH = CAMERA_HEIGHT_IN - TARGET_HEIGHT_IN;
		double pitchRad = Math.toRadians(CAMERA_PITCH_DEG - ty);
		if (Math.tan(pitchRad) <= 0.0) return null;

		// Forward distance along camera optical axis on floor plane
		double xFwd = dH / Math.tan(pitchRad);
		// Lateral distance (positive left, negative right) accounting for 3D camera pitch angle
		double yLat = - (xFwd * Math.tan(Math.toRadians(tx))) / Math.cos(pitchRad);

		// Robot-relative coordinates (accounting for physical camera mounting offsets)
		double xRobot = xFwd + CAMERA_FORWARD_OFFSET_IN;
		double yRobot = yLat + CAMERA_LATERAL_OFFSET_IN;

		double heading = p.heading();
		double cosH = Math.cos(heading);
		double sinH = Math.sin(heading);

		// Transform from robot-relative to field-relative coordinates
		double targetX = p.x() + xRobot * cosH - yRobot * sinH;
		double targetY = p.y() + xRobot * sinH + yRobot * cosH;

		return new double[]{ targetX, targetY };
	}

	public final Follower follower;
	public final MotorConfig fr, fl, br, bl;
	public final Vaccum vaccum;

	private PurplePathing pathManager;
	private MarrowPathPlanner pathPlanner = new MarrowPathPlanner();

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
	private boolean targetIsStable = false;
	private double alignedStartTime = -1.0;

	private double[] secondBallFieldPos = null;
	private double secondBallTime = -10.0;
	private double lastSearchSpinDir = 1.0;

	private double chaseStartTime = -10.0;
	private double lastTimeoutTime = -10.0;
	private double[] timedOutTargetPos = null;
	private double distGate = CHASE_DISTANCE_GATE_IN;

	private static class TargetCandidate {
		final double tx;
		final double ty;
		final double dist;
		final double[] fieldPos;

		TargetCandidate(double tx, double ty, double dist, double[] fieldPos) {
			this.tx = tx;
			this.ty = ty;
			this.dist = dist;
			this.fieldPos = fieldPos;
		}
	}

	private Pose zeroOrigin;
	public final HardwareMap hardwareMap;

	public PurpleDrive(HardwareMap hardwareMap, Vaccum vaccum)
	{
		this.hardwareMap = hardwareMap;
		this.follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
		this.vaccum = vaccum;

		this.fr = new MotorConfig.Builder(hardwareMap, Names.FRONTRIGHT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).build();
		this.fl = new MotorConfig.Builder(hardwareMap, Names.FRONTLEFT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).inverted().build();
		this.br = new MotorConfig.Builder(hardwareMap, Names.BACKRIGHT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).build();
		this.bl = new MotorConfig.Builder(hardwareMap, Names.BACKLEFT, MotorConfig.Position.EXPLOSHER, 415.2, 1620).zeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE).inverted().build();

		PurpleMemory.initialize(hardwareMap, follower);
		runtime.reset();
	}

	public static double STOP_HOLD_DURATION_SEC = 0.8;

	public static void startLime(HardwareMap hardwareMap, int pipelineIndex) {
		LimeUtil.start(hardwareMap, 100);
		LimeUtil.setPipeline(pipelineIndex);
	}

	public void holdAndKillMomentum(double durationSec) {
		if (follower == null) return;
		Pose current = follower.pose();
		if (current == null || Double.isNaN(current.x()) || Double.isNaN(current.y()) || Double.isNaN(current.heading())) {
			return;
		}

		// Set BRAKE mode on drive motors to actively stop momentum
		try {
			if (hardwareMap != null) {
				String[] motorNames = {Names.FRONTLEFT, Names.FRONTRIGHT, Names.BACKLEFT, Names.BACKRIGHT};
				for (String name : motorNames) {
					try {
						DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
						if (motor != null) {
							motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
						}
					} catch (Exception ignored) {}
				}
			}
		} catch (Exception ignored) {}

		follower.hold(current);
		mode = Mode.HOLD;

		ElapsedTime timer = new ElapsedTime();
		while (timer.seconds() < durationSec) {
			follower.update();
			android.os.SystemClock.sleep(10);
		}
	}

	public void destroy() {
		holdAndKillMomentum(STOP_HOLD_DURATION_SEC);
		savePose();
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
	public MarrowPathPlanner pathPlanner() { return pathPlanner; }
	public void setPathPlanner(MarrowPathPlanner planner) {
		if (planner != null) {
			pathPlanner = planner;
			pathManager = new PurplePathing(follower, pathPlanner);
		}
	}
	public double lastTx() { return lastTx; }
	public double lastDist() { return lastDist; }
	public double txVelocity() { return txVelocity; }
	public double distVelocity() { return distVelocity; }
	public boolean targetIsStable() { return targetIsStable; }
	public double alignedStartTime() { return alignedStartTime; }
	public double[] secondBallFieldPos() { return secondBallFieldPos; }
	public boolean hasSecondBallMemory() { return secondBallFieldPos != null; }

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

	public void chasePollen(double distanceGateInches) {
		this.distGate = distanceGateInches;
		chasePollen();
	}

	public void chasePollen() {
		lastSeenTime = -10.0; lastUpdateTime = 0.0; lastTx = 0.0; lastDist = 0.0;
		txVelocity = 0.0; distVelocity = 0.0; lastTurn = 0.0; lastForward = 0.0;
		targetIsStable = false; alignedStartTime = -1.0;
		chaseStartTime = -10.0; lastTimeoutTime = -10.0; timedOutTargetPos = null;
		if (runtime.seconds() - secondBallTime > 10.0) {
			secondBallFieldPos = null; secondBallTime = -10.0;
		}
		lastSearchSpinDir = SEARCH_SPIN_POWER < 0.0 ? -1.0 : 1.0;
		mode = Mode.CHASE;
	}

	public void chaseOn(double distanceGateInches) {
		this.distGate = distanceGateInches;
		chaseOn();
	}

	public void chaseOn() { if (mode != Mode.CHASE) chasePollen(); }
	public void chaseOff() {
		if (mode != Mode.CHASE) return;
		if (pathManager != null) mode = Mode.PATH;
		else mode = Mode.MANUAL;
	}

	public void setChase(boolean chasing, double distGate) {
		this.distGate = distGate;
		setChase(chasing);
	}

	public void setChase(boolean chasing) { if (chasing) chaseOn(); else chaseOff(); }
	public void toggleChase() { setChase(!isChasing()); }
	public boolean isChasing() { return mode == Mode.CHASE; }

	public void setDistGate(double distanceInches) {
		this.distGate = distanceInches;
	}

	public double getDistGate() {
		return this.distGate;
	}

	public void startPath(PurpleChain chain, boolean holdEnd, Runnable onComplete) {
		if (pathManager == null) pathManager = new PurplePathing(follower, pathPlanner);
		pathManager.startChain(chain, holdEnd, onComplete);
		mode = Mode.PATH;
	}

	public void savePose() {
		if (PurpleMemory.Instance == null || PurpleMemory.Instance.persist() == null) return;
		Pose p = follower.pose();
		if (p == null || Double.isNaN(p.x()) || Double.isNaN(p.y()) || Double.isNaN(p.heading())) return;
		Map<String, String> values = new HashMap<>();
		values.put("PrevX", String.valueOf(p.x()));
		values.put("PrevY", String.valueOf(p.y()));
		values.put("PrevHeading", String.valueOf(Math.toDegrees(p.heading())));
		PurpleMemory.Instance.persist().setAll(values);
	}

	public void restorePose(Pose fallbackPose) {
		if (PurpleMemory.Instance == null || PurpleMemory.Instance.persist() == null) {
			follower.setPose(fallbackPose);
			follower.update();
			return;
		}

		// Ensure Pinpoint hardware has completed IMU calibration before restoring pose
		try {
			GoBildaPinpointDriver pinpoint = hardwareMap != null ?
					hardwareMap.get(GoBildaPinpointDriver.class, "odo") : null;
			if (pinpoint != null) {
				long startTime = System.currentTimeMillis();
				while (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.CALIBRATING
						&& (System.currentTimeMillis() - startTime) < 1500) {
					try { Thread.sleep(50); } catch (InterruptedException ignored) {}
					pinpoint.update();
				}
			}
		} catch (Exception ignored) {}

		try {
			String xStr = PurpleMemory.Instance.persist().get("PrevX");
			String yStr = PurpleMemory.Instance.persist().get("PrevY");
			String headingStr = PurpleMemory.Instance.persist().get("PrevHeading");

			if (xStr == null || yStr == null || headingStr == null) {
				follower.setPose(fallbackPose);
				follower.update();
				return;
			}

			double x = Double.parseDouble(xStr);
			double y = Double.parseDouble(yStr);
			double headingDeg = Double.parseDouble(headingStr);

			if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(headingDeg)) {
				follower.setPose(fallbackPose);
				follower.update();
				return;
			}

			Pose p = new Pose(x, y, Math.toRadians(headingDeg));
			follower.setPose(p);
			follower.update();
		} catch (Exception e) {
			follower.setPose(fallbackPose);
			follower.update();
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
		if (mode != Mode.PATH || pathManager == null) pathPlanner.update(follower.pose());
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

	private void addCandidateIfValid(List<TargetCandidate> list, double tx, double ty, double ta, double confidence) {
		// Minimum confidence for neural net detections (0.20 / 20%)
		if (confidence > 0.0 && confidence < (confidence <= 1.0 ? 0.20 : 20.0)) return;

		double dist = distanceToBall(tx, ty);
		double gate = distGate > 0.0 ? distGate : CHASE_DISTANCE_GATE_IN;
		double maxDist = gate > 0.0 ? gate : 150.0;
		if (dist < 2.0 || dist > maxDist) return;
		double[] pos = getTargetFieldPosition(tx, ty);
		if (pos == null) return;

		// Ignore candidate if it is near a recently timed-out unreachable target position
		double now = runtime.seconds();
		if (timedOutTargetPos != null) {
			if (now - lastTimeoutTime < CHASE_TIMEOUT_COOLDOWN_SEC) {
				double dx = pos[0] - timedOutTargetPos[0];
				double dy = pos[1] - timedOutTargetPos[1];
				if (Math.hypot(dx, dy) < 12.0) {
					return;
				}
			} else {
				timedOutTargetPos = null;
			}
		}

		for (TargetCandidate c : list) {
			if (Math.abs(c.tx - tx) < 1.5 && Math.abs(c.ty - ty) < 1.5) {
				return;
			}
		}
		list.add(new TargetCandidate(tx, ty, dist, pos));
	}

	private void addCandidateIfValid(List<TargetCandidate> list, double tx, double ty) {
		addCandidateIfValid(list, tx, ty, 1.0, 1.0);
	}

	public List<TargetCandidate> updateTargetCandidates() {
		double now = runtime.seconds();
		boolean hasTarget = LimeUtil.hasValidTarget();
		LLResult result = hasTarget ? LimeUtil.getResult() : null;
		List<TargetCandidate> candidates = new ArrayList<>();

		if (result != null && result.isValid()) {
			// Check color pipeline results
			List<LLResultTypes.ColorResult> colorResults = result.getColorResults();
			if (colorResults != null) {
				for (LLResultTypes.ColorResult cr : colorResults) {
					addCandidateIfValid(candidates, cr.getTargetXDegrees(), cr.getTargetYDegrees(), cr.getTargetArea(), 1.0);
				}
			}

			// Check detector pipeline results
			List<LLResultTypes.DetectorResult> detectorResults = result.getDetectorResults();
			if (detectorResults != null) {
				for (LLResultTypes.DetectorResult dr : detectorResults) {
					addCandidateIfValid(candidates, dr.getTargetXDegrees(), dr.getTargetYDegrees(), dr.getTargetArea(), dr.getConfidence());
				}
			}

			// Fallback: If no color/detector candidates found, check primary result (tx, ty)
			if (candidates.isEmpty()) {
				if (result.getTx() != 0.0 || result.getTy() != 0.0 || result.getTa() >= 0.001) {
					addCandidateIfValid(candidates, result.getTx(), result.getTy(), result.getTa(), 1.0);
				}
			}

			if (!candidates.isEmpty()) {
				// Closest ball is always primary. Remember the second-closest
				// ball's field position for search mode; keep that memory when
				// only one ball remains visible.
				candidates.sort((a, b) -> Double.compare(a.dist, b.dist));

				if (candidates.size() >= 2) {
					secondBallFieldPos = candidates.get(1).fieldPos.clone();
					secondBallTime = now;
				}
			}
		}

		if (secondBallFieldPos != null && (now - secondBallTime > 10.0)) {
			secondBallFieldPos = null;
		}

		return candidates;
	}

	private void doChase() {
		double now = runtime.seconds();
		List<TargetCandidate> candidates = updateTargetCandidates();

		double selectedTx = 0.0;
		double selectedTy = 0.0;
		boolean targetFound = false;
		TargetCandidate primary = null;

		if (!candidates.isEmpty()) {
			// Always chase the closest detected ball. The second-closest ball
			// is memory for search mode only, not an alternate chase target.
			primary = candidates.get(0);
			selectedTx = primary.tx;
			selectedTy = primary.ty;
			targetFound = true;
		}

		// Handle chase attempt timeout for unreachable targets
		if (targetFound) {
			if (chaseStartTime < 0.0) {
				chaseStartTime = now;
			} else if (now - chaseStartTime > CHASE_ATTEMPT_TIMEOUT_SEC) {
				// Attempt timeout triggered: target is unreachable
				if (primary != null && primary.fieldPos != null) {
					timedOutTargetPos = primary.fieldPos.clone();
					lastTimeoutTime = now;
				}
				targetFound = false;
				chaseStartTime = -10.0;
				lastSeenTime = -10.0;
				targetIsStable = false;
				alignedStartTime = -1.0;
			}
		} else {
			chaseStartTime = -10.0;
		}

		if (targetFound) {
			lastSeenTime = now;
			double rawDist = distanceToBall(selectedTx, selectedTy);
			double dt = lastUpdateTime > 0.0 ? Math.max(0.01, now - lastUpdateTime) : 0.02;
			double alpha = 0.35;
			double txF = lastUpdateTime > 0.0 ? (alpha * selectedTx + (1.0 - alpha) * lastTx) : selectedTx;
			double dF = lastUpdateTime > 0.0 ? (alpha * rawDist + (1.0 - alpha) * lastDist) : rawDist;

			txVelocity = lastUpdateTime > 0.0 ? (txF - lastTx) / dt : 0.0;
			distVelocity = lastUpdateTime > 0.0 ? (dF - lastDist) / dt : 0.0;

			lastTx = txF;
			lastDist = dF;
			lastUpdateTime = now;

			boolean isAligned = Math.abs(txF) <= STABLE_TX_TOLERANCE;
			boolean isLowVelocity = Math.abs(txVelocity) <= MAX_TARGET_TX_VELOCITY;

			if (!targetIsStable) {
				if (isAligned && isLowVelocity) {
					if (alignedStartTime < 0.0) {
						alignedStartTime = now;
					}
					if ((now - alignedStartTime) >= STABLE_TIME_SEC) {
						targetIsStable = true;
					}
				} else {
					alignedStartTime = -1.0;
				}
			}

			double turn = clip(txF * TURN_KP * REVERSE_TURN);
			double forward = 0.0;

			// Once target is faced and stable, engage forward drive and chase continuously
			if (targetIsStable) {
				// Math.max ensures the error is never negative (which would reverse the robot)
				double distErr = Math.max(0.0, dF - STOP_DIST_IN);
				double align = MathUtil.clamp(1.0 - (Math.abs(txF) / 30.0), 0.15, 1.0);
				forward = clip(distErr * DRIVE_KP * align);

				// If we are close enough to intake, force a minimum forward power to push into the pollen
				if (dF <= INTAKE_DIST && Math.abs(txF) < TX_ALIGN_THRESHOLD) {
					forward = clip(Math.max(forward, INTAKE_POWER));
					if (AUTO_INTAKE) {
						vaccum.setPower(1.0);
					}
				} else if (AUTO_INTAKE) {
					vaccum.setPower(0.0);
				}
			} else if (AUTO_INTAKE) {
				vaccum.setPower(0.0);
			}

			lastTurn = turn;
			lastForward = forward;
			drive(forward, 0.0, turn);

		} else {
			double lostFor = lastSeenTime > 0.0 ? (now - lastSeenTime) : 999.0;
			boolean closeRangePush = (lastDist <= INTAKE_DIST) && (lostFor <= INTAKE_PUSH_DURATION_SEC);
			boolean predictiveCoast = (!closeRangePush) && (lostFor <= 1.0);

			if (closeRangePush) {
				// Target went out of camera view while close in front of the robot.
				// Continue driving forward and running intake to finish intaking the pollen.
				double pFwd = clip(Math.max(lastForward, INTAKE_POWER));
				double pTurn = clip(lastTurn * 0.5);
				drive(pFwd, 0.0, pTurn);
				if (AUTO_INTAKE) {
					vaccum.setPower(1.0);
				}
			} else if (predictiveCoast) {
				double decay = Math.max(0.0, 1.0 - (lostFor / 1.0));
				double pTurn = clip(lastTurn + (txVelocity * 0.005 * REVERSE_TURN));
				double safeDistVel = Math.max(0.0, distVelocity);
				double pFwd = clip(Math.max(0.0, lastForward) + (safeDistVel * DRIVE_PRED_GAIN));
				drive(pFwd * decay, 0.0, pTurn * decay);
				if (AUTO_INTAKE) {
					vaccum.setPower(0.0);
				}
			} else {
				targetIsStable = false;
				alignedStartTime = -1.0;

				// If we remember a second ball, pick the initial search spin direction
				// toward where it was last seen, then consume the memory so we proceed with
				// smooth searching in that direction without oscillating back and forth.
				if (secondBallFieldPos != null) {
					if (now - secondBallTime <= 10.0) {
						Pose currentPose = follower.pose();
						if (currentPose != null) {
							double dx = secondBallFieldPos[0] - currentPose.x();
							double dy = secondBallFieldPos[1] - currentPose.y();
							double angleToBall = Math.atan2(dy, dx);
							double angleError = MathUtil.normalizeAngle(angleToBall - currentPose.heading());

							if (Math.abs(angleError) > Math.toRadians(3.0)) {
								double dir = Math.signum(angleError);
								if (dir != 0.0) {
									lastSearchSpinDir = dir;
								}
							}
						}
					}
					secondBallFieldPos = null;
				}

				double spinPower = Math.abs(SEARCH_SPIN_POWER) * lastSearchSpinDir;
				drive(0.0, 0.0, spinPower);
				if (AUTO_INTAKE) vaccum.setPower(0.0);
			}
		}
	}

	private void drive(double forward, double strafe, double turn) {
		if (fallback || mode == Mode.FALLBACK) {
			double sDir = -strafe;
			double tDir = -turn;

			fl.setPower(forward + sDir + tDir);
			fr.setPower(forward - sDir - tDir);
			bl.setPower(forward - sDir + tDir);
			br.setPower(forward + sDir - tDir);
		} else {
			ManualDrive.driveOrHold(follower, forward, strafe, turn);
		}
	}

	private double clip(double v) { return Math.max(-MAX_POWER, Math.min(MAX_POWER, v)); }

	public double distanceToBall(double ty) {
		return distanceToBall(0.0, ty);
	}

	public double distanceToBall(double tx, double ty) {
		double dH = CAMERA_HEIGHT_IN - TARGET_HEIGHT_IN;
		double pitchRad = Math.toRadians(CAMERA_PITCH_DEG - ty);
		if (Math.tan(pitchRad) <= 0.0) return 0.0;

		double xFwd = dH / Math.tan(pitchRad);
		double yLat = - (xFwd * Math.tan(Math.toRadians(tx))) / Math.cos(pitchRad);

		double xRobot = xFwd + CAMERA_FORWARD_OFFSET_IN;
		double yRobot = yLat + CAMERA_LATERAL_OFFSET_IN;

		return Math.hypot(xRobot, yRobot);
	}
}
