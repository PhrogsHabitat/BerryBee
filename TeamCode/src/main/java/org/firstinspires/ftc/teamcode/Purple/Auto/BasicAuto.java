package org.firstinspires.ftc.teamcode.Purple.Auto;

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

@Autonomous(name = "BasicAuto", group = "Purple")
public class BasicAuto extends PurpleOpMode {

    private PurpleDrive drive;

    public Explosher explosher;
    public Vaccum vaccum;

    public ElapsedTime flickTimer;

    private final ElapsedTime saveTimer = new ElapsedTime();
    private static final long SAVE_INTERVAL_MS = 1000;

    private final ElapsedTime chaseTimer = new ElapsedTime();
    private static final double CHASE_MAX_SEC = 15.0;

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

    @Override
    public void create() {

        vaccum = new Vaccum(hardwareMap);
        drive = new PurpleDrive(hardwareMap, vaccum);
        drive.setPose(startPose);
        PurpleDrive.startLime(hardwareMap, 2);

        explosher = new Explosher(hardwareMap);
        explosher.setGateState(Explosher.FLICKER, Explosher.GateState.PASS);
        explosher.setGateState(Explosher.BLOCKER, Explosher.GateState.PASS);

        flickTimer = new ElapsedTime();
        flickTimer.startTime();

        saveTimer.reset();

        PurplePath path1 = new PurplePath.Line("stay still and shoot", startPose2, 4)
                .onStart(() -> path1OnStart())
                .onComplete(() -> path1Oncomplete());

        PurplePath path2 = new PurplePath.Line("Get TO nector", nectarPose1, 0.5)
                .onStart(() -> path2OnStart())
                .onComplete(() -> path2Oncomplete());

        PurplePath path3 = new PurplePath.Line("get THE nector", nectarPose2, 0.5)
                .onStart(() -> path3OnStart())
                .onComplete(() -> path3Oncomplete());

        PurplePath path4 = new PurplePath.Line("move to shoot", shootPose, 4)
                .onStart(() -> path4OnStart())
                .onComplete(() -> path4Oncomplete());

        PurplePath path5 = new PurplePath.Curve("grab pollen", pollenPose, curvePose, 0.5)
                .onStart(() -> path5OnStart())
                .onComplete(() -> path5Oncomplete());

        PurplePath path6 = new PurplePath.Curve("move to shoot again", shootPose2, curvePose, 4)
                .onStart(() -> path6OnStart())
                .onComplete(() -> path6Oncomplete());

        PurplePath path7 = new PurplePath.Line("go home", homePose, 1)
                .onStart(() -> path7OnStart())
                .onComplete(() -> path7Oncomplete());

        PurpleChain chain = new PurpleChain(path1, path2, path3, path4, path5, path6, path7)
                .onComplete(() -> DebugUtil.logAdd("Chain fully finished"));

        drive.startPath(chain, true, () -> drive.savePose());

        DebugUtil.setTelemetry(telemetry);

    }

    public void path1OnStart() {
        flickTimer.reset();
        shouldExplode = true;
    }
    public void path1Oncomplete() {
        shouldFlick = true;
    }

    public void path2OnStart() {
        shouldExplode = false;
        shouldFlick = false;
    }
    public void path2Oncomplete() {
    }

    public void path3OnStart() {
        shouldSuck = true;
    }
    public void path3Oncomplete() {
        shouldSuck = false;
    }

    public void path4OnStart() {
        shouldExplode = true;
    }
    public void path4Oncomplete() {
        shouldFlick = true;
        drive.setChase(true);
        chaseTimer.reset();
    }

    public void path5OnStart() {
        shouldSuck = true;
        shouldExplode = false;
        shouldFlick = false;
    }
    public void path5Oncomplete() {
    }

    public void path6OnStart() {
        shouldSuck = false;
        shouldExplode = true;
    }
    public void path6Oncomplete() {
        shouldFlick = true;
    }

    public void path7OnStart() {
        shouldExplode = false;
        shouldFlick = false;
    }
    public void path7Oncomplete() {
        drive.savePose();
    }

    @Override
    public void update() {

        drive.update();
        explosher.update();

        updateExplosher();
        updateFingers();
        updateVaccum();

        // Only the timeout ends the chase automatically.
        if (drive.isChasing() && chaseTimer.seconds() > CHASE_MAX_SEC) {
            drive.setChase(false);
        }

        if (saveTimer.milliseconds() > SAVE_INTERVAL_MS) {
            drive.savePose();
            saveTimer.reset();
        }

        String cur = (drive.pathManager() != null) ? drive.pathManager().curPath() : "NONE";
        DebugUtil.logAdd("Current Path: " + cur);
        DebugUtil.logAdd("Drive Mode: " + drive.mode());
        DebugUtil.update();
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
            gateToggle(Explosher.BLOCKER, false);
        } else {
            gateToggle(Explosher.FLICKER, true);
            gateToggle(Explosher.BLOCKER, true);
        }
    }

    public void updateVaccum() {
        // PurpleDrive.doChase() owns the vaccum during CHASE (AUTO_INTAKE).
        if (drive.isChasing()) return;
        suckToggle(shouldSuck);
    }

    public void gateToggle(int gate, boolean open) {
        Explosher.GateState block = open ? Explosher.GateState.PASS : Explosher.GateState.STOP;
        explosher.setGateState(gate, block);
    }

    public void exploToggle(boolean on) {
        int motor1 = on ? 2900 : 0;
        int motor2 = on ? 2900 : 0;
        explosher.setRPM(1, motor1);
        explosher.setRPM(2, motor2);
    }

    private void suckToggle(boolean suck) {
        if (suck) vaccum.setPower(1.0);
        else vaccum.setPower(0);
    }

    @Override
    public void destroy() {
        if (drive != null) {
            drive.savePose();
            drive.destroy();
        }
    }
}