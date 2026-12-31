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

@Autonomous(name = "AutoAuto", group = "Purple")
public class AutoAuto extends PurpleOpMode {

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
//    private final Pose poseStartPose = new Pose(56, 10, Math.toRadians(270));
//    private final Pose posePollenShoot = new Pose(37, 19, Math.toRadians(230));

    private final Pose poseStartPose = new Pose(56, 8.5, Math.toRadians(270));
    private final Pose posePollenShoot = new Pose(62.5, 8.5, Math.toRadians(270));
    private final Pose spotPose = new Pose(62.5, 8.5, Math.toRadians(80));
    private final Pose poseNectorPose1 = new Pose(10, 86, Math.toRadians(90));
    private final Pose poseNectorPose2 = new Pose(10, 95, Math.toRadians(90));
    private final Pose poseNectorShoot = new Pose(39, 125, Math.toRadians(128));
    private final Pose spotPose2 = new Pose(39.01, 125, Math.toRadians(128));
    private final Pose poseNectorPose3 = new Pose(20, 95, Math.toRadians(180));
    private final Pose poseNectorPose4 = new Pose(14, 95, Math.toRadians(180));

    private final Pose startPose = poseStartPose;

    @Override
    public void create() {
        vaccum = new Vaccum(hardwareMap);
        drive = new PurpleDrive(hardwareMap, vaccum);

        drive.setDistGate(121.5);
        drive.setPose(startPose);
        PurpleDrive.setAvoidance(false); // Temporary so it can shoot preload without getting pushed away
        PurpleDrive.startLime(hardwareMap, Constants.BLUE_NECTOR);

        explosher = new Explosher(hardwareMap);
        explosher.setGateState(Explosher.FLICKER, Explosher.GateState.PASS);
        explosher.setGateState(Explosher.BLOCKER, Explosher.GateState.PASS);

        flickTimer = new ElapsedTime();
        flickTimer.startTime();
        saveTimer.reset();

        PurplePath path1 = new PurplePath.Line("pollenShoot", posePollenShoot, 5)
                .onStart(() -> path1OnStart())
                .onComplete(() -> path1OnComplete());

        PurplePath spotPath = new PurplePath.Line("chase", spotPose, 1)
                .onStart(() -> spotPathOnStart())
                .onComplete(() -> spotPathOnComplete());

        PurplePath path2 = new PurplePath.Line("nectorPose1", poseNectorPose1, 1)
                .onStart(() -> path2OnStart())
                .onComplete(() -> path2OnComplete());

        PurplePath path3 = new PurplePath.Line("nectorPose2", poseNectorPose2, 0.5)
                .onStart(() -> path3OnStart())
                .onComplete(() -> path3OnComplete());

        PurplePath path4 = new PurplePath.Line("nectorShoot", poseNectorShoot, 5)
                .onStart(() -> path4OnStart())
                .onComplete(() -> path4OnComplete());

        PurplePath spotPath2 = new PurplePath.Line("chase", spotPose2, 1.5)
                .onStart(() -> spotPath2OnStart())
                .onComplete(() -> spotPath2OnComplete());

        PurplePath path5 = new PurplePath.Line("nectorPose3", poseNectorPose3, 1.5)
                .onStart(() -> path5OnStart())
                .onComplete(() -> path5OnComplete());

        PurplePath path6 = new PurplePath.Line("nectorPose4", poseNectorPose4, 0.5)
                .onStart(() -> path6OnStart())
                .onComplete(() -> path6OnComplete());

        PurpleChain chain = new PurpleChain(path1, spotPath, path2, path3, path4, spotPath2, path5, path6)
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

    public void spotPathOnStart()
    {
        // TODO: Add actions to run when this path completes.
    }

    public void spotPathOnComplete()
    {
        // TODO: Add actions to run when this path completes.
    }

    public void path2OnStart()
    {
        shouldExplode = false;
        shouldBlock = true;

        PurpleDrive.setAvoidance(true);

        setChaseMode(true, 72.0);
        chaseTimer.reset();
    }

    public void path2OnComplete()
    {
        // TODO: Add actions to run when this path completes.
    }

    public void path3OnStart()
    {
        shouldSuck = true;
    }

    public void path3OnComplete()
    {
        shouldSuck = false;
        shouldExplode = true;
    }

    public void path4OnStart()
    {
        // TODO: Add actions to run when this path completes.
    }

    public void path4OnComplete()
    {
        shouldFlick = true;
    }

    public void spotPath2OnStart()
    {
        shouldExplode = false;
        shouldFlick = false;
    }

    public void spotPath2OnComplete()
    {
        setChaseMode(true, 72);
        chaseTimer.reset();

    }

    public void path5OnStart() {
        // TODO: Add actions to run when this path starts.
    }

    public void path5OnComplete() {
        // TODO: Add actions to run when this path completes.
    }

    public void path6OnStart() {
        // TODO: Add actions to run when this path starts.
    }

    public void path6OnComplete() {
        // TODO: Add actions to run when this path completes.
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

    /**
     * Enables or disables the drive's chase behavior.
     * Call setChaseMode(true) from a path callback to begin chasing.
     */
    public void setChaseMode(boolean enabled, double distGate)
    {
        if (enabled) {
            chaseTimer.reset();
        }
        drive.setChase(enabled, distGate);
    }

    public void updateExplosher()
    {
        exploToggle(shouldExplode);
    }

    public void updateFingers()
    {
        if (shouldFlick)
        {
            gateToggle(Explosher.FLICKER, false);
            if (flickTimer.milliseconds() > 1000)
            {
                gateToggle(Explosher.FLICKER, true);
                flickTimer.reset();
                flickTimer.startTime();
            }
        }
        else
        {
            gateToggle(Explosher.FLICKER, true);
        }

        if (!shouldBlock)
        {
            gateToggle(Explosher.BLOCKER, false);
        }
        else {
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
