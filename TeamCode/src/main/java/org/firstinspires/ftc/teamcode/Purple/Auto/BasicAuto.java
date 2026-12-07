package org.firstinspires.ftc.teamcode.Purple.Auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Purple.Components.Drive.PurpleDrive;
import org.firstinspires.ftc.teamcode.Purple.Components.Explosher.Explosher;
import org.firstinspires.ftc.teamcode.Purple.Components.OpMode.PurpleOpMode;
import org.firstinspires.ftc.teamcode.Purple.Components.Vaccum.Vaccum;
import org.firstinspires.ftc.teamcode.Purple.Pathing.PurpleChain;
import org.firstinspires.ftc.teamcode.Purple.Pathing.PurplePath;
import org.firstinspires.ftc.teamcode.Purple.Utils.DebugUtil;

import java.util.Locale;

@Autonomous(name = "BasicAuto", group = "Purple")
@Configurable
public class BasicAuto extends PurpleOpMode {

    public static boolean USE_CHASE = true;
    public static double CHASE_TIMEOUT_S = 10.0;
    public static int CHASE_PIPELINE = 1;
    public static double PRE_CHASE_DELAY_MS = 1200;

    public static double MIN_CHASE_TIME_S = 10;
    public static int REQUIRED_COMPLETE_FRAMES = 5;

    private PurpleDrive drive;

    public Explosher explosher;
    public Vaccum vaccum;

    public ElapsedTime flickTimer;

    private final ElapsedTime saveTimer = new ElapsedTime();
    private static final long SAVE_INTERVAL_MS = 1000;

    public boolean shouldExplode = false;
    public boolean shouldFlick = false;
    public boolean shouldSuck = false;

    private final Pose startPose = new Pose(56, 10, Math.toRadians(270));
    private final Pose startPose2 = new Pose(50, 19, Math.toRadians(245));
    private final Pose nectarPose1 = new Pose(10, 86, Math.toRadians(90));
    private final Pose nectarPose2 = new Pose(10, 95, Math.toRadians(90));
    private final Pose shootPose = new Pose(39, 125, Math.toRadians(128));
    private final Pose shootPose2 = new Pose(32, 122, Math.toRadians(120));

    private final Pose pollenPose = new Pose(10, 10, Math.toRadians(270));
    private final Pose homePose = new Pose(14, 90, Math.toRadians(180));
    private final Pose curvePose = new Pose(30, 105);

    private final ElapsedTime chaseTimer = new ElapsedTime();
    private final ElapsedTime preChaseTimer = new ElapsedTime();
    private boolean pendingChase = false;
    private boolean chaseStarted = false;
    private boolean chaseComplete = false;
    private int consecutiveCompleteFrames = 0;

    @Override
    public void create() {

        vaccum = new Vaccum(hardwareMap);

        drive = new PurpleDrive(hardwareMap, vaccum);
        drive.setPose(startPose);

        if (USE_CHASE)
            PurpleDrive.startLime(hardwareMap, CHASE_PIPELINE);

        explosher = new Explosher(hardwareMap);

        explosher.setGateState(Explosher.FLICKER, Explosher.GateState.PASS);
        explosher.setGateState(Explosher.BLOCKER, Explosher.GateState.PASS);

        flickTimer = new ElapsedTime();
        flickTimer.startTime();

        saveTimer.reset();

        drive.startPath(buildPreChain(), true, this::onPreChainComplete);

        DebugUtil.setTelemetry(telemetry);
    }

    @Override
    public void update() {

        drive.update();
        explosher.update();

        updateExplosher();
        updateFingers();
        updateVaccum();

        chaseHandOff();

        // Periodic save so a force-stop mid-auto still leaves a usable pose.
        if (saveTimer.milliseconds() > SAVE_INTERVAL_MS)
        {
            drive.savePose();
            saveTimer.reset();
        }

        // logging
        DebugUtil.logAdd("Drive Mode: " + drive.mode());
        if (drive.mode() == PurpleDrive.Mode.PATH && drive.pathManager() != null)
            DebugUtil.logAdd("Current Path: " + drive.pathManager().curPath());

        if (pendingChase)
            DebugUtil.logAdd(String.format(Locale.US,
                    "[PRE-CHASE] %.0f / %.0f ms",
                    preChaseTimer.milliseconds(), PRE_CHASE_DELAY_MS));

        if (chaseStarted && !chaseComplete)
        {
            boolean minTimeMet = chaseTimer.seconds() >= MIN_CHASE_TIME_S;
            DebugUtil.logAdd(String.format(Locale.US,
                    "[CHASE] t=%.2fs / %.2fs  TX=%.1f  dist=%.1f  complete=%s  streak=%d/%d  minTime=%s",
                    chaseTimer.seconds(), CHASE_TIMEOUT_S,
                    drive.lastTx(), drive.lastDist(),
                    drive.isChaseComplete(),
                    consecutiveCompleteFrames, REQUIRED_COMPLETE_FRAMES,
                    minTimeMet));
        }

        DebugUtil.update();
    }

    private PurpleChain buildPreChain()
    {
        PurplePath path1 = new PurplePath("stay still and shoot",
                Paths.line(startPose, startPose2).linear(startPose, startPose2), 4)
                .onStart(() -> path1OnStart())
                .onComplete(() -> path1Oncomplete());

        PurplePath path2 = new PurplePath("Get TO nector",
                Paths.line(startPose2, nectarPose1).linear(startPose2, nectarPose1), 0.5)
                .onStart(() -> path2OnStart())
                .onComplete(() -> path2Oncomplete());

        PurplePath path3 = new PurplePath("get THE nector",
                Paths.line(nectarPose1, nectarPose2).linear(nectarPose1, nectarPose2), 0.5)
                .onStart(() -> path3OnStart())
                .onComplete(() -> path3Oncomplete());

        PurplePath path4 = new PurplePath("move to shoot",
                Paths.line(nectarPose2, shootPose).linear(nectarPose2, shootPose), 4)
                .onStart(() -> path4OnStart())
                .onComplete(() -> path4Oncomplete());

        PurplePath path5 = new PurplePath("grab pollen",
                Paths.curve(shootPose, curvePose, pollenPose).linear(shootPose, pollenPose), 0.5)
                .onStart(() -> path5OnStart())
                .onComplete(() -> path5Oncomplete());

        PurplePath path6 = new PurplePath("move to shoot again",
                Paths.curve(pollenPose, curvePose, shootPose2).linear(pollenPose, shootPose2), 4)
                .onStart(() -> path6OnStart())
                .onComplete(() -> path6Oncomplete());

        return new PurpleChain(path1, path2, path3, path4, path5, path6);
    }

    private PurpleChain buildPostChain()
    {
        Pose entry = drive.pose();
        if (entry == null) entry = shootPose2;

        PurplePath path7 = new PurplePath("go home",
                Paths.line(entry, homePose).linear(entry, homePose), 1)
                .onStart(() -> path7OnStart())
                .onComplete(() -> path7Oncomplete());

        return new PurpleChain(path7)
                .onComplete(() -> DebugUtil.logAdd("Chain fully finished"));
    }

    private void onPreChainComplete()
    {
        if (!USE_CHASE)
        {
            drive.startPath(buildPostChain(), true, () -> drive.savePose());
            return;
        }

        // Let path6's flicker at shootPose2 finish before we start chasing.
        pendingChase = true;
        preChaseTimer.reset();
    }

    private void chaseHandOff()
    {
        // Pending: waiting for path6 flicker to finish
        if (pendingChase)
        {
            if (preChaseTimer.milliseconds() < PRE_CHASE_DELAY_MS) return;

            pendingChase = false;

            // Turn the Vaccum on before we start chasing
            shouldSuck = true;
            shouldExplode = false;
            shouldFlick = false;

            // Start the chase
            chaseStarted = true;
            chaseComplete = false;
            consecutiveCompleteFrames = 0;
            chaseTimer.reset();
            drive.chasePollen();
            return;
        }

        // Active chase: wait for debounced completion or timeout
        if (!chaseStarted || chaseComplete) return;
        if (drive.mode() != PurpleDrive.Mode.CHASE) return;

        // Debounce: require N consecutive frames of isChaseComplete() == true
        if (drive.isChaseComplete())
            consecutiveCompleteFrames++;
        else
            consecutiveCompleteFrames = 0;

        boolean minTimeMet = chaseTimer.seconds() >= MIN_CHASE_TIME_S;
        boolean reached = minTimeMet && consecutiveCompleteFrames >= REQUIRED_COMPLETE_FRAMES;
        boolean timeout = chaseTimer.seconds() > CHASE_TIMEOUT_S;

        if (!reached && !timeout) return;

        chaseComplete = true;
        shouldSuck = false;

        DebugUtil.logAdd("Chase done (" + (reached ? "target" : "timeout")
                + ", streak=" + consecutiveCompleteFrames
                + "). Resuming path.");

        drive.startPath(buildPostChain(), true, () -> drive.savePose());
    }

    public void path1OnStart()
    {
        // Explo on
        flickTimer.reset();
        shouldExplode = true;
    }
    public void path1Oncomplete()
    {
        shouldFlick = true;
    }

    public void path2OnStart()
    {
        // Explo off
        // Intake off
        shouldExplode = false;
        shouldFlick = false;

    }
    public void path2Oncomplete()
    {

    }

    public void path3OnStart()
    {
        // Intake on
        shouldSuck = true;
    }
    public void path3Oncomplete()
    {
        // Intake off
        shouldSuck = false;
    }

    public void path4OnStart()
    {
        shouldExplode = true;
    }
    public void path4Oncomplete()
    {
        // Explo off
        shouldFlick = true;
    }

    public void path5OnStart()
    {
        // Intake on
        shouldSuck = true;
        shouldExplode = false;
        shouldFlick = false;
    }
    public void path5Oncomplete()
    {

    }

    public void path6OnStart()
    {
        // intake off
        shouldSuck = false;
        shouldExplode = true;
    }
    public void path6Oncomplete()
    {
        // explo on
        shouldFlick = true;
    }

    public void path7OnStart()
    {
        // explo off
        shouldExplode = false;
        shouldFlick = false;
    }
    public void path7Oncomplete()
    {
        drive.savePose();
    }

    public void updateExplosher()
    {
        if (shouldExplode)
        {
            exploToggle(true);
        }
        else
        {
            exploToggle(false);
        }
    }

    public void updateFingers()
    {
        if (shouldFlick)
        {
            gateToggle(Explosher.FLICKER, false);
            if (flickTimer.milliseconds() > 1000) {
                gateToggle(Explosher.FLICKER, true);
                flickTimer.reset();
                flickTimer.startTime();
            }
            gateToggle(Explosher.BLOCKER, false);
        }
        else
        {
            // Reset timers or whatever
            gateToggle(Explosher.FLICKER, true);
            gateToggle(Explosher.BLOCKER, true);
        }
    }

    public void updateVaccum()
    {
        if (shouldSuck)
        {
            suckToggle(true);
        }
        else
        {
            suckToggle(false);
        }
    }

    public void gateToggle(int gate, boolean open)
    {
        Explosher.GateState block = open ? Explosher.GateState.PASS : Explosher.GateState.STOP;

        explosher.setGateState(gate, block);
    }

    public void exploToggle(boolean on)
    {
        int motor1 = on ? 2900 : 0;
        int motor2 = on ? 2900 : 0;

        explosher.setRPM(1, motor1);
        explosher.setRPM(2, motor2);
    }

    private void suckToggle(boolean suck) {
        if (suck) {
            vaccum.setPower(1.0);
        }
        else {
            vaccum.setPower(0);
        }
    }

    @Override
    public void destroy()
    {
        drive.savePose();
        drive.destroy();
        if (explosher != null) explosher.stop();
    }
}