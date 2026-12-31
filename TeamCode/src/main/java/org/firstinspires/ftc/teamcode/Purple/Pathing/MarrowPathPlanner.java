package org.firstinspires.ftc.teamcode.Purple.Pathing;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.skeletonarmy.marrow.weaver.HeadingPolicy;
import com.skeletonarmy.marrow.weaver.PathConfig;
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.weaver.WeaverBuilder;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Robot-facing, per-route adapter for Marrow Weaver and Pedro Pathing. */
public final class MarrowPathPlanner {
    private final List<ZoneEntry> zones = new ArrayList<>();
    private PathConfig config = new PathConfig();

    public MarrowPathPlanner addObstacle(Zone obstacle) {
        return addZone(obstacle, null, null);
    }

    public MarrowPathPlanner addObstacle(Zone obstacle, Runnable onEnter, Runnable onLeave) {
        return addZone(obstacle, onEnter, onLeave);
    }

    /** Add a Marrow zone and optional callbacks that fire on entry and exit. */
    public MarrowPathPlanner addZone(Zone zone, Runnable onEnter, Runnable onLeave) {
        if (zone == null) throw new IllegalArgumentException("Zone cannot be null");
        zones.add(new ZoneEntry(zone, onEnter, onLeave, true));
        return this;
    }

    /** Add a callback region that is monitored but is not treated as a path obstacle. */
    public MarrowPathPlanner addRegion(Zone region, Runnable onEnter, Runnable onLeave) {
        if (region == null) throw new IllegalArgumentException("Region cannot be null");
        zones.add(new ZoneEntry(region, onEnter, onLeave, false));
        return this;
    }

    public MarrowPathPlanner addRectangle(double centerX, double centerY, double width, double height) {
        return addObstacle(new PolygonZone(new Point(centerX, centerY), width, height));
    }

    public MarrowPathPlanner addRectangle(double centerX, double centerY, double width, double height,
                                          Runnable onEnter, Runnable onLeave) {
        return addZone(new PolygonZone(new Point(centerX, centerY), width, height), onEnter, onLeave);
    }

    public MarrowPathPlanner addCircle(double centerX, double centerY, double radius) {
        return addObstacle(new CircleZone(new Point(centerX, centerY), radius));
    }

    public MarrowPathPlanner addCircle(double centerX, double centerY, double radius,
                                       Runnable onEnter, Runnable onLeave) {
        return addZone(new CircleZone(new Point(centerX, centerY), radius), onEnter, onLeave);
    }

    /** Add off-field zones around a rectangular playable area; opt in per robot/auto. */
    public MarrowPathPlanner addFieldBoundary(double minX, double minY, double maxX, double maxY, double thickness) {
        if (!(maxX > minX) || !(maxY > minY) || !(thickness > 0.0)) {
            throw new IllegalArgumentException("Field bounds and thickness must be positive");
        }
        double width = maxX - minX;
        double height = maxY - minY;
        double midX = (minX + maxX) / 2.0;
        double midY = (minY + maxY) / 2.0;
        addRectangle(minX - thickness / 2.0, midY, thickness, height + 2.0 * thickness);
        addRectangle(maxX + thickness / 2.0, midY, thickness, height + 2.0 * thickness);
        addRectangle(midX, minY - thickness / 2.0, width, thickness);
        addRectangle(midX, maxY + thickness / 2.0, width, thickness);
        return this;
    }

    public MarrowPathPlanner obstacles(Iterable<? extends Zone> zones) {
        List<Zone> copied = new ArrayList<>();
        if (zones != null) for (Zone zone : zones) {
            if (zone == null) throw new IllegalArgumentException("Obstacle cannot be null");
            copied.add(zone);
        }
        this.zones.clear();
        this.zones.removeIf(entry -> entry.obstacle);
        for (Zone zone : copied) this.zones.add(new ZoneEntry(zone, null, null, true));
        return this;
    }

    public MarrowPathPlanner clearObstacles() {
        zones.removeIf(entry -> entry.obstacle);
        return this;
    }

    public List<Zone> getObstacles() {
        List<Zone> result = new ArrayList<>();
        for (ZoneEntry entry : zones) if (entry.obstacle) result.add(entry.zone);
        return Collections.unmodifiableList(result);
    }

    public List<Zone> getZones() {
        List<Zone> result = new ArrayList<>();
        for (ZoneEntry entry : zones) result.add(entry.zone);
        return Collections.unmodifiableList(result);
    }

    public MarrowPathPlanner config(PathConfig config) {
        if (config == null) throw new IllegalArgumentException("PathConfig cannot be null");
        this.config = config;
        return this;
    }

    public PathConfig getConfig() { return config; }

    /** Generate a route through optional ordered waypoints and then to the destination. */
    public synchronized Path route(Pose start, Pose end, Pose... waypoints) {
        if (start == null || end == null) throw new IllegalArgumentException("Start and end poses are required");
        synchronized (Weaver.class) {
            Weaver.setConfig(config);
            WeaverBuilder builder = Weaver.builder()
                    .start(toPoint(start))
                    .ordered()
                    .obstacles(zoneList());
            if (waypoints != null) {
                for (Pose waypoint : waypoints) if (waypoint != null) builder.addTarget(toPoint(waypoint));
            }
            return convert(builder.end(toPoint(end), HeadingPolicy.LOCKED).generate(), start, end);
        }
    }

    /** Let callers use the full Weaver builder for target ordering and other route options. */
    public synchronized Path route(Pose start, RouteRequest request) {
        if (start == null || request == null) throw new IllegalArgumentException("Start and request are required");
        synchronized (Weaver.class) {
            Weaver.setConfig(config);
            WeaverBuilder builder = Weaver.builder().start(toPoint(start)).obstacles(zoneList());
            request.configure(builder);
            Path generated = PedroPathingConverter.toPath(builder.generate());
            Pose end = request.endPose();
            return end == null ? generated : generated.linear(start, end);
        }
    }

    public boolean contains(double x, double y) {
        Point point = new Point(x, y);
        for (ZoneEntry entry : zones) if (entry.obstacle && entry.zone.contains(point)) return true;
        return false;
    }

    /** Poll the robot pose and fire configured callbacks when it crosses zone boundaries. */
    public void update(Pose pose) {
        if (pose == null) return;
        Point point = toPoint(pose);
        for (ZoneEntry entry : zones) {
            boolean inside = entry.zone.contains(point);
            if (inside != entry.inside) {
                Runnable callback = inside ? entry.onEnter : entry.onLeave;
                entry.inside = inside;
                if (callback != null) {
                    try {
                        callback.run();
                    } catch (RuntimeException exception) {
                        exception.printStackTrace();
                    }
                }
            }
        }
    }

    private List<Zone> zoneList() {
        List<Zone> result = new ArrayList<>();
        for (ZoneEntry entry : zones) if (entry.obstacle) result.add(entry.zone);
        return result;
    }

    private static Path convert(com.skeletonarmy.marrow.weaver.PathResult result, Pose start, Pose end) {
        return PedroPathingConverter.toPath(result).linear(start, end);
    }

    private static Point toPoint(Pose pose) { return new Point(pose.x(), pose.y(), pose.heading()); }

    private static final class ZoneEntry {
        final Zone zone;
        final Runnable onEnter;
        final Runnable onLeave;
        final boolean obstacle;
        boolean inside;

        ZoneEntry(Zone zone, Runnable onEnter, Runnable onLeave, boolean obstacle) {
            this.zone = zone;
            this.onEnter = onEnter;
            this.onLeave = onLeave;
            this.obstacle = obstacle;
        }
    }

    @FunctionalInterface
    public interface RouteRequest {
        void configure(WeaverBuilder builder);
        default Pose endPose() { return null; }
    }
}
