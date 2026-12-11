// PurplePath.java
package org.firstinspires.ftc.teamcode.Purple.Pathing;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PurplePath
{
	@FunctionalInterface
	public interface PathBuilder
	{
		Path build (Pose startPose);
	}

	private final String name;
	private final PathBuilder pathBuilder;
	private final double waitTimeSec;
	private Path builtPath;
	private Runnable onComplete;
	private Runnable onStart;

	public PurplePath (String name, PathBuilder pathBuilder, double waitTimeSec)
	{
		this.name = name;
		this.pathBuilder = pathBuilder;
		this.waitTimeSec = waitTimeSec;
	}

	/** Wrap an already-built Path. The start pose passed at runtime is ignored. */
	public PurplePath (String name, Path path, double waitTimeSec)
	{
		this(name, startPose -> path, waitTimeSec);
		this.builtPath = path;
	}

	/** Build (or rebuild) the underlying Path using the given start pose. */
	public Path buildPath (Pose startPose)
	{
		this.builtPath = pathBuilder.build(startPose);
		return this.builtPath;
	}

	public Path getPath () { return builtPath; }

	public String getName () { return name; }

	public double getWaitTimeSec () { return waitTimeSec; }

	/**
	 * Set the per-path onStart callback. Runs right when the path begins.
	 */
	public PurplePath onStart (Runnable onStart)
	{
		this.onStart = onStart;
		return this;
	}

	/**
	 * Set the per-path onComplete callback. Fired exactly once, the moment
	 * the follower reports the path is done (or its hold point is reached).
	 */
	public PurplePath onComplete (Runnable onComplete)
	{
		this.onComplete = onComplete;
		return this;
	}

	/** Internal: run the configured onStart if present. */
	public void runOnStart ()
	{
		if (onStart != null)
		{
			try { onStart.run(); }
			catch (Exception e) { e.printStackTrace(); }
		}
	}

	/** Internal: run the configured onComplete if present. */
	public void runOnComplete ()
	{
		if (onComplete != null)
		{
			try { onComplete.run(); }
			catch (Exception e) { e.printStackTrace(); }
		}
	}

	/** Straight-line path. Start point taken from the robot's live pose. */
	public static class Line extends PurplePath
	{
		public Line (String name, Pose endPose, double waitTimeSec)
		{
			super(name, start -> Paths.line(start, endPose).linear(start, endPose), waitTimeSec);
		}

		public Line (Pose endPose, double waitTimeSec)
		{
			this("Line -> " + endPose, endPose, waitTimeSec);
		}
	}

	/** Curved path. Start pose taken from the robot's live pose. */
	public static class Curve extends PurplePath
	{
		public Curve (String name, Pose endPose, Pose controlPoint, double waitTimeSec)
		{
			super(name, start -> Paths.curve(start, controlPoint, endPose).linear(start, endPose), waitTimeSec);
		}

		public Curve (Pose endPose, Pose controlPoint, double waitTimeSec)
		{
			this("Curve -> " + endPose, endPose, controlPoint, waitTimeSec);
		}
	}
}