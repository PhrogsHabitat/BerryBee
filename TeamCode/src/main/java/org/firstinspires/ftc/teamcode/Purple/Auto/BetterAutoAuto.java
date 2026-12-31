package org.firstinspires.ftc.teamcode.Purple.Auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Purple.Components.Drive.PurpleDrive;
import org.firstinspires.ftc.teamcode.Purple.Components.Explosher.Explosher;
import org.firstinspires.ftc.teamcode.Purple.Components.OpMode.PurpleOpMode;
import org.firstinspires.ftc.teamcode.Purple.Components.Vaccum.Vaccum;
import org.firstinspires.ftc.teamcode.Purple.Constants;
import org.firstinspires.ftc.teamcode.Purple.Pathing.PurpleChain;
import org.firstinspires.ftc.teamcode.Purple.Pathing.PurplePath;
import org.firstinspires.ftc.teamcode.Purple.Utils.DebugUtil;

@Autonomous(name = "BetterAutoAuto", group = "Purple")
public class BetterAutoAuto extends PurpleOpMode {

    private PurpleDrive drive;

    public Explosher explosher;
    public Vaccum vaccum;

    public ElapsedTime flickTimer;

    private final ElapsedTime saveTimer = new ElapsedTime();
    private static final long SAVE_INTERVAL_MS = 50;

    private final ElapsedTime chaseTimer = new ElapsedTime();
    private static final double CHASE_MAX_SEC = 5.0;

    public boolean shouldExplode = false;
    public boolean shouldFlick = false;
    public boolean shouldBlock = true;
    public boolean shouldSuck = false;

    // Every pose declared by the Pedro export is emitted below, including start.
    private final Pose startPose = new Pose(56, 8.5, Math.toRadians(270));
    private final Pose poseStartToShoot = new Pose(62.5, 8.5, Math.toRadians(270));
    private final Pose poseTurnForwardStart = new Pose(62.5, 8.5, Math.toRadians(270));
    private final Pose poseTurnForward = new Pose(62, 8.5, Math.toRadians(80));
    private final Pose poseToNectarGetStart = new Pose(62, 8.5, Math.toRadians(80));
    private final Pose poseToNectarGet = new Pose(9, 86, Math.toRadians(90));
    private final Pose poseNectarGetStart = new Pose(9, 86, Math.toRadians(90));
    private final Pose poseNectarGet = new Pose(9, 115, Math.toRadians(90));
    private final Pose poseToNectarShootStart = new Pose(9, 115, Math.toRadians(90));
    private final Pose poseToNectarShoot = new Pose(39, 125, Math.toRadians(128));
    private final Pose poseTurnForwardAgainStart = new Pose(39, 125, Math.toRadians(128));
    private final Pose poseTurnForwardAgain = new Pose(38.5, 125, Math.toRadians(290));
    private final Pose poseToNectarShootAgainStart = new Pose(38.5, 125, Math.toRadians(290));
    private final Pose poseToNectarShootAgain = new Pose(39, 125, Math.toRadians(128));
    private final Pose poseToParkStart = new Pose(39, 125, Math.toRadians(128));
    private final Pose poseToPark = new Pose(9, 92, Math.toRadians(90));

    @Override
    public void create() {
        vaccum = new Vaccum(hardwareMap);
        drive = new PurpleDrive(hardwareMap, vaccum);

        drive.setDistGate(121.5);
        drive.setPose(startPose);
        PurpleDrive.setAvoidance(false); // Temporary so it can shoot preload without getting pushed away
        PurpleDrive.setTrackIndex(1);
        PurpleDrive.startLime(hardwareMap, Constants.BLUE_NECTOR);

        explosher = new Explosher(hardwareMap);
        explosher.setGateState(Explosher.FLICKER, Explosher.GateState.PASS);
        explosher.setGateState(Explosher.BLOCKER, Explosher.GateState.PASS);

        flickTimer = new ElapsedTime();
        flickTimer.startTime();
        saveTimer.reset();

        PurplePath startToShoot = new PurplePath.Line("startToShoot", poseStartToShoot, 5)
                .onStart(() -> path1OnStart())
                .onComplete(() -> path1OnComplete());

        PurplePath turnForward = new PurplePath.Line("turnForward", poseTurnForward, 0.5)
                .onStart(() -> path2OnStart())
                .onComplete(() -> path2OnComplete());

        PurplePath toNectarGet = new PurplePath.Line("toNectarGet", poseToNectarGet, 0.5)
                .onStart(() -> path3OnStart())
                .onComplete(() -> path3OnComplete());

        PurplePath nectarGet = new PurplePath.Line("nectarGet", poseNectarGet, 0.5)
                .onStart(() -> path4OnStart())
                .onComplete(() -> path4OnComplete());

        PurplePath toNectarShoot = new PurplePath.Line("toNectarShoot", poseToNectarShoot, 3.5)
                .onStart(() -> path5OnStart())
                .onComplete(() -> path5OnComplete());

        PurplePath turnForwardAgain = new PurplePath.Line("turnForwardAgain", poseTurnForwardAgain, 0.5)
                .onStart(() -> path6OnStart())
                .onComplete(() -> path6OnComplete());

        PurplePath toNectarShootAgain = new PurplePath.Line("toNectarShootAgain", poseToNectarShootAgain, 5)
                .onStart(() -> path7OnStart())
                .onComplete(() -> path7OnComplete());

        PurplePath toPark = new PurplePath.Line("toPark", poseToPark, 0.5)
                .onStart(() -> path8OnStart())
                .onComplete(() -> path8OnComplete());

        PurpleChain chain = new PurpleChain(startToShoot, turnForward, toNectarGet, nectarGet, toNectarShoot, turnForwardAgain, toNectarShootAgain, toPark)
                .onComplete(() -> DebugUtil.logAdd("Chain fully finished"));

        drive.startPath(chain, true, () -> drive.savePose());
        DebugUtil.setTelemetry(telemetry);
    }

    public void path1OnStart() {
        shouldExplode = true;
    }

    public void path1OnComplete() {
        shouldBlock = false;
    }

    public void path2OnStart() {
        // TODO: Add actions to run when this path starts.
    }

    public void path2OnComplete() {
        // TODO: Add actions to run when this path completes.
    }

    public void path3OnStart() {
        shouldExplode = false;
        shouldBlock = true;

        PurpleDrive.setAvoidance(true);

        setChaseMode(true, 72.0);
        chaseTimer.reset();
        PurpleDrive.setTrackIndex(2);
    }

    public void path3OnComplete() {
        PurpleDrive.setTrackIndex(1);
    }

    public void path4OnStart() {
        shouldSuck = true;
    }

    public void path4OnComplete() {
        shouldSuck = false;
    }

    public void path5OnStart() {
        shouldExplode = true;
    }

    public void path5OnComplete() {
        shouldFlick = true;
    }

    public void path6OnStart() {
        shouldExplode = false;
        shouldFlick = false;
    }

    public void path6OnComplete() {
        setChaseMode(true, 72);
        chaseTimer.reset();

        PurpleDrive.setTrackIndex(2);
    }

    public void path7OnStart() {
        shouldExplode = true;
        PurpleDrive.setTrackIndex(1);
    }

    public void path7OnComplete() {
        shouldFlick = true;
    }

    public void path8OnStart() {
        shouldExplode = false;
        shouldFlick = false;
    }

    public void path8OnComplete() {

    }

    @Override
    public void update() {
        drive.update();
        explosher.update();

        updateExplosher();
        updateFingers();
        updateVaccum();

        if (drive.isChasing() && chaseTimer.seconds() > CHASE_MAX_SEC) {
            setChaseMode(false, 72);
        }

        if (saveTimer.milliseconds() > SAVE_INTERVAL_MS) {
            drive.savePose();
            saveTimer.reset();
        }

        String currentPath = (drive.pathManager() != null)
                ? drive.pathManager().curPath()
                : "NONE";
        DebugUtil.logAdd("Current Path: " + currentPath);
        DebugUtil.logAdd("Drive Mode: " + drive.mode());
        DebugUtil.update();
    }

    public void setChaseMode(boolean enabled) {
        setChaseMode(enabled, 72.0);
    }

    public void setChaseMode(boolean enabled, double distGate) {
        if (enabled) {
            chaseTimer.reset();
        }
        drive.setChase(enabled, distGate);
    }

    public void updateExplosher() {
        exploToggle(shouldExplode);
    }

    public void updateFingers() {
        if (shouldFlick) {
            gateToggle(Explosher.FLICKER, false);
            if (flickTimer.milliseconds() > 1000) {
                gateToggle(Explosher.FLICKER, true);
                flickTimer.reset();
                flickTimer.startTime();
            }
        } else {
            gateToggle(Explosher.FLICKER, true);
        }

        if (!shouldBlock) {
            gateToggle(Explosher.BLOCKER, false);
        } else {
            gateToggle(Explosher.BLOCKER, true);
        }
    }

    public void updateVaccum() {
        // PurpleDrive owns vacuum control during CHASE (AUTO_INTAKE).
        if (drive.isChasing()) return;
        suckToggle(shouldSuck);
    }

    public void gateToggle(int gate, boolean open) {
        Explosher.GateState state = open
                ? Explosher.GateState.PASS
                : Explosher.GateState.STOP;
        explosher.setGateState(gate, state);
    }

    public void exploToggle(boolean on) {
        int motor1 = on ? Explosher.TARGET_RPM : 0;
        int motor2 = on ? Explosher.TARGET_RPM - 200 : 0;
        explosher.setRPM(1, motor1);
        explosher.setRPM(2, motor2);
    }

    private void suckToggle(boolean suck) {
        vaccum.setPower(suck ? 1.0 : 0.0);
    }

    @Override
    public void destroy() {
        if (drive != null) {
            drive.destroy();
        }
    }
}
