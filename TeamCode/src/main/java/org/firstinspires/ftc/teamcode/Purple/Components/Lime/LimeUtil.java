package org.firstinspires.ftc.teamcode.Purple.Components.Lime;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.Purple.Names;

import java.util.List;

public final class LimeUtil
{
	private static final double METERS_TO_INCHES = 39.3701;

	private static Limelight3A limelight = null;
	private static IMU imu = null;
	private static boolean initialized = false;

	/**
	 * Initializes Limelight and IMU orientation source.
	 *
	 * @param hardwareMap FTC hardware map.
	 * @param pollHz      Limelight poll rate.
	 * @return True when initialization succeeds.
	 */
	public static boolean start (HardwareMap hardwareMap, int pollHz)
	{

		try
		{
			limelight = hardwareMap.get(Limelight3A.class, Names.LIME);
			imu = hardwareMap.get(IMU.class, "imu");
			limelight.setPollRateHz(pollHz);
			limelight.start();
			initialized = true;
			return true;
		} catch (Exception ignored)
		{
			limelight = null;
			imu = null;
			initialized = false;
			return false;
		}
	}

	/**
	 * Updates robot orientation input for Limelight.
	 */
	public static void update ()
	{

		if (!isInitialized() || imu == null)
		{
			return;
		}

		YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
		double yaw = orientation.getYaw(AngleUnit.DEGREES);
//		limelight.updateRobotOrientation(yaw);
	}

	/**
	 * Stops Limelight and clears initialization state.
	 */
	public static void stop ()
	{

		if (limelight != null)
		{
			try
			{
				limelight.stop();
			} catch (Exception ignored)
			{
			}
		}

		limelight = null;
		imu = null;
		initialized = false;
	}

	/**
	 * Gets whether Limelight is initialized and available.
	 *
	 * @return True when initialized.
	 */
	public static boolean isInitialized ()
	{

		return initialized && limelight != null;
	}

	/**
	 * Switches active Limelight pipeline.
	 *
	 * @param pipeline Pipeline index.
	 */
	public static void setPipeline (int pipeline)
	{

		if (isInitialized())
		{
			limelight.pipelineSwitch(pipeline);
		}
	}

	/**
	 * Sets Limelight LED mode.
	 *
	 * @param mode LED mode value.
	 */
	public static void setLedMode (int mode)
	{

		if (isInitialized())
		{
			// Limelight3A SDK wrapper currently does not expose LED mode in this project.
		}
	}

	/**
	 * Gets latest Limelight result.
	 *
	 * @return Latest result or null when unavailable.
	 */
	public static LLResult getResult ()
	{

		if (!isInitialized())
		{
			return null;
		}

		try
		{
			return limelight.getLatestResult();
		} catch (Exception ignored)
		{
			return null;
		}
	}

	/**
	 * Gets whether Limelight has a valid target.
	 *
	 * @return True when a valid target is present.
	 */
	public static boolean hasValidTarget ()
	{

		LLResult result = getResult();
		return result != null && result.isValid();
	}

	/**
	 * Gets total count of detected targets from Limelight (checking color and detector pipeline results).
	 *
	 * @return Number of detected targets.
	 */
	public static final double MIN_TARGET_AREA = 0.01; // Minimum 0.01% image area (keeps distant targets)
	public static final double MIN_DETECTOR_CONFIDENCE = 0.20; // Minimum 20% confidence for neural detector

	public static boolean isColorResultValid(LLResultTypes.ColorResult cr)
	{
		return cr != null && cr.getTargetArea() >= MIN_TARGET_AREA;
	}

	public static boolean isDetectorResultValid(LLResultTypes.DetectorResult dr)
	{
		if (dr == null) return false;
		if (dr.getTargetArea() < MIN_TARGET_AREA) return false;
		double conf = dr.getConfidence();
		if (conf <= 1.0)
		{
			return conf >= MIN_DETECTOR_CONFIDENCE;
		}
		return conf >= (MIN_DETECTOR_CONFIDENCE * 100.0);
	}

	/**
	 * Gets total count of valid detected targets from Limelight (filtering out speckles/noise).
	 *
	 * @return Number of detected targets.
	 */
	public static int getTargetCount ()
	{
		LLResult result = getResult();
		if (result == null || !result.isValid())
		{
			return 0;
		}

		int count = 0;
		List<LLResultTypes.ColorResult> colorResults = result.getColorResults();
		if (colorResults != null)
		{
			for (LLResultTypes.ColorResult cr : colorResults)
			{
				if (isColorResultValid(cr)) count++;
			}
		}
		List<LLResultTypes.DetectorResult> detectorResults = result.getDetectorResults();
		if (detectorResults != null)
		{
			for (LLResultTypes.DetectorResult dr : detectorResults)
			{
				if (isDetectorResultValid(dr)) count++;
			}
		}

		if (count == 0 && (result.getTx() != 0.0 || result.getTy() != 0.0 || result.getTa() >= MIN_TARGET_AREA))
		{
			count = 1;
		}

		return count;
	}

	/**
	 * Gets whether a second target (second ball) is currently seen by Limelight.
	 *
	 * @return True when 2 or more valid targets are detected.
	 */
	public static boolean hasSecondTarget ()
	{
		return getTargetCount() >= 2;
	}

	/**
	 * Gets horizontal target offset in degrees of the second detected target.
	 *
	 * @return Horizontal offset or 0 when unavailable.
	 */
	public static double getSecondTx ()
	{
		LLResult result = getResult();
		if (result == null || !result.isValid())
		{
			return 0.0;
		}

		List<Double> validTx = new java.util.ArrayList<>();
		List<LLResultTypes.ColorResult> colorResults = result.getColorResults();
		if (colorResults != null)
		{
			for (LLResultTypes.ColorResult cr : colorResults)
			{
				if (isColorResultValid(cr)) validTx.add(cr.getTargetXDegrees());
			}
		}
		List<LLResultTypes.DetectorResult> detectorResults = result.getDetectorResults();
		if (detectorResults != null)
		{
			for (LLResultTypes.DetectorResult dr : detectorResults)
			{
				if (isDetectorResultValid(dr)) validTx.add(dr.getTargetXDegrees());
			}
		}

		return validTx.size() >= 2 ? validTx.get(1) : 0.0;
	}

	/**
	 * Gets vertical target offset in degrees of the second detected target.
	 *
	 * @return Vertical offset or 0 when unavailable.
	 */
	public static double getSecondTy ()
	{
		LLResult result = getResult();
		if (result == null || !result.isValid())
		{
			return 0.0;
		}

		List<Double> validTy = new java.util.ArrayList<>();
		List<LLResultTypes.ColorResult> colorResults = result.getColorResults();
		if (colorResults != null)
		{
			for (LLResultTypes.ColorResult cr : colorResults)
			{
				if (isColorResultValid(cr)) validTy.add(cr.getTargetYDegrees());
			}
		}
		List<LLResultTypes.DetectorResult> detectorResults = result.getDetectorResults();
		if (detectorResults != null)
		{
			for (LLResultTypes.DetectorResult dr : detectorResults)
			{
				if (isDetectorResultValid(dr)) validTy.add(dr.getTargetYDegrees());
			}
		}

		return validTy.size() >= 2 ? validTy.get(1) : 0.0;
	}

	/**
	 * Gets horizontal target offset in degrees.
	 *
	 * @return Horizontal offset or 0 when unavailable.
	 */
	public static double getTx ()
	{

		LLResult result = getResult();
		return (result != null && result.isValid()) ? result.getTx() : 0.0;
	}

	/**
	 * Gets vertical target offset in degrees.
	 *
	 * @return Vertical offset or 0 when unavailable.
	 */
	public static double getTy ()
	{

		LLResult result = getResult();
		return (result != null && result.isValid()) ? result.getTy() : 0.0;
	}

	/**
	 * Gets target area fraction.
	 *
	 * @return Target area or 0 when unavailable.
	 */
	public static double getTa ()
	{

		LLResult result = getResult();
		return (result != null && result.isValid()) ? result.getTa() : 0.0;
	}

	/**
	 * Gets estimated target distance in inches.
	 *
	 * @return Distance in inches or 0 when unavailable.
	 */
	public static double getTd ()
	{

		LLResult result = getResult();
		return (result != null && result.isValid()) ? result.getBotposeAvgDist() * METERS_TO_INCHES : 0.0;
	}

	/**
	 * Calculates estimated distance in inches to a target on the ground using vertical offset angle (ty)
	 * and Limelight camera geometry.
	 *
	 * @param cameraHeightInches Lens height from floor in inches.
	 * @param targetHeightInches Target center height from floor in inches.
	 * @param cameraPitchDegrees Downward camera pitch angle in degrees.
	 * @return Estimated distance in inches, or 0.0 when target is unavailable/invalid.
	 */
	public static double distanceToTargetFromTy (double cameraHeightInches, double targetHeightInches, double cameraPitchDegrees)
	{

		LLResult result = getResult();
		if (result == null || !result.isValid())
		{
			return 0.0;
		}

		double ty = result.getTy();
		double angleRad = Math.toRadians(cameraPitchDegrees - ty);
		double deltaH = cameraHeightInches - targetHeightInches;
		if (Math.tan(angleRad) <= 0.0)
		{
			return 0.0;
		}

		return deltaH / Math.tan(angleRad);
	}

	/**
	 * Gets first visible fiducial ID.
	 *
	 * @return Fiducial ID or -1 when unavailable.
	 */
	public static int getPrimaryFiducialId ()
	{

		LLResult result = getResult();
		if (result == null || !result.isValid())
		{
			return -1;
		}

		List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
		if (fiducials == null || fiducials.isEmpty())
		{
			return -1;
		}

		return fiducials.get(0).getFiducialId();
	}

	/**
	 * Gets the robot's field‑relative pose from the latest Limelight result.
	 * The pose is returned as a Pedro Pathing Pose (x, y in inches, heading in radians).
	 *
	 * @return Pose if a valid AprilTag is detected, otherwise null.
	 */
	public static com.pedropathing.math.Pose getRobotPose ()
	{

		LLResult result = getResult();
		if (result == null || !result.isValid())
		{
			return null;
		}
		Pose3D botpose = result.getBotpose();
		if (botpose == null)
		{
			return null;
		}
		double xInches = botpose.getPosition().x * METERS_TO_INCHES;
		double yInches = botpose.getPosition().y * METERS_TO_INCHES;
		double headingRad = botpose.getOrientation().getYaw(); // returns radians
		return new com.pedropathing.math.Pose(xInches, yInches, headingRad);
	}

	/**
	 * Gets underlying Limelight hardware object.
	 *
	 * @return Limelight instance or null.
	 */
	public static Limelight3A getLimelight ()
	{

		return limelight;
	}
}