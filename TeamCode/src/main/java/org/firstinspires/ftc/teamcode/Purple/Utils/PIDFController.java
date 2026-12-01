package org.firstinspires.ftc.teamcode.Purple.Utils;

/**
 * An adjustable PIDF (Proportional-Integral-Derivative-Feedforward) velocity controller
 * designed for controlling motor velocity to match a target velocity.
 * <p>
 * Features:
 * <ul>
 *     <li>Adjustable PIDF gains (kP, kI, kD, kF)</li>
 *     <li>Nano-second time-delta tracking for rate-independent integration and derivation</li>
 *     <li>Integral anti-windup clamping</li>
 *     <li>Low-pass filtered derivative term to attenuate encoder measurement noise</li>
 *     <li>Individual component inspection (P, I, D, F terms) for tuning and telemetry</li>
 * </ul>
 */
public class PIDFController
{
	private double kP;
	private double kI;
	private double kD;
	private double kF;

	private double target = 0.0;
	private double outputMin = -1.0;
	private double outputMax = 1.0;
	private double maxIntegral = 1.0;
	private double tolerance = 5.0;
	private double derivativeFilterAlpha = 0.2; // 0.0 = unfiltered, 1.0 = instant

	// Internal state
	private double integralSum = 0.0;
	private double lastError = 0.0;
	private double filteredDerivative = 0.0;
	private long lastTimestampNs = 0L;

	// Component outputs for inspection/telemetry
	private double pTerm = 0.0;
	private double iTerm = 0.0;
	private double dTerm = 0.0;
	private double fTerm = 0.0;
	private double lastOutput = 0.0;

	/**
	 * Constructs a PIDFController with initial gains of 0.
	 */
	public PIDFController ()
	{
		this(0.0, 0.0, 0.0, 0.0);
	}

	/**
	 * Constructs a PIDFController with specified gains.
	 *
	 * @param kP Proportional gain.
	 * @param kI Integral gain.
	 * @param kD Derivative gain.
	 * @param kF Feedforward gain.
	 */
	public PIDFController (double kP, double kI, double kD, double kF)
	{
		setPIDF(kP, kI, kD, kF);
	}

	/**
	 * Sets the PIDF gains.
	 *
	 * @param kP Proportional gain.
	 * @param kI Integral gain.
	 * @param kD Derivative gain.
	 * @param kF Feedforward gain.
	 */
	public void setPIDF (double kP, double kI, double kD, double kF)
	{
		this.kP = kP;
		this.kI = kI;
		this.kD = kD;
		this.kF = kF;
	}

	public double getKP ()
	{
		return kP;
	}

	public void setKP (double kP)
	{
		this.kP = kP;
	}

	public double getKI ()
	{
		return kI;
	}

	public void setKI (double kI)
	{
		this.kI = kI;
	}

	public double getKD ()
	{
		return kD;
	}

	public void setKD (double kD)
	{
		this.kD = kD;
	}

	public double getKF ()
	{
		return kF;
	}

	public void setKF (double kF)
	{
		this.kF = kF;
	}

	public double getTarget ()
	{
		return target;
	}

	/**
	 * Sets the target setpoint (e.g. target velocity in RPM or Ticks/Sec).
	 * If setpoint changes significantly or is zeroed, integral state is updated.
	 *
	 * @param target Desired target velocity.
	 */
	public void setTarget (double target)
	{
		if (Math.abs(target) < 1e-6)
		{
			resetIntegral();
		}
		this.target = target;
	}

	/**
	 * Calculates the output power for the motor based on current velocity measurement.
	 *
	 * @param currentVelocity Measured motor velocity (must match setpoint units, e.g. RPM or Ticks/Sec).
	 * @return Motor command power bounded between outputMin and outputMax.
	 */
	public double calculate (double currentVelocity)
	{
		return calculate(currentVelocity, this.target);
	}

	/**
	 * Sets a new target setpoint and calculates output power for current velocity.
	 *
	 * @param currentVelocity Measured motor velocity.
	 * @param targetVelocity  Target velocity setpoint.
	 * @return Bounded output power command.
	 */
	public double calculate (double currentVelocity, double targetVelocity)
	{
		this.target = targetVelocity;

		long nowNs = System.nanoTime();

		if (lastTimestampNs == 0L)
		{
			lastTimestampNs = nowNs;
			lastError = targetVelocity - currentVelocity;
			fTerm = kF * targetVelocity;
			pTerm = kP * lastError;
			iTerm = 0.0;
			dTerm = 0.0;
			lastOutput = MathUtil.clamp(pTerm + fTerm, outputMin, outputMax);
			return lastOutput;
		}

		double dt = (nowNs - lastTimestampNs) / 1e9;
		lastTimestampNs = nowNs;

		if (dt <= 0.0)
		{
			dt = 1e-4;
		}

		double error = targetVelocity - currentVelocity;

		// Feedforward calculation
		fTerm = kF * targetVelocity;

		// Proportional calculation
		pTerm = kP * error;

		// Integral calculation with anti-windup clamp
		integralSum += error * dt;
		if (kI != 0.0)
		{
			double rawITerm = kI * integralSum;
			iTerm = MathUtil.clamp(rawITerm, -maxIntegral, maxIntegral);
			// Prevent integralSum growth beyond clamped iTerm
			integralSum = iTerm / kI;
		}
		else
		{
			iTerm = 0.0;
			integralSum = 0.0;
		}

		// Derivative calculation with low-pass filter
		double rawDerivative = (error - lastError) / dt;
		if (derivativeFilterAlpha > 0.0 && derivativeFilterAlpha < 1.0)
		{
			filteredDerivative += derivativeFilterAlpha * (rawDerivative - filteredDerivative);
		}
		else
		{
			filteredDerivative = rawDerivative;
		}
		dTerm = kD * filteredDerivative;

		lastError = error;

		// Total output clamped
		double totalOutput = pTerm + iTerm + dTerm + fTerm;
		lastOutput = MathUtil.clamp(totalOutput, outputMin, outputMax);

		return lastOutput;
	}

	/**
	 * Returns true if current velocity error is within the configured tolerance.
	 *
	 * @param currentVelocity Measured motor velocity.
	 * @return True if within tolerance of target.
	 */
	public boolean atTarget (double currentVelocity)
	{
		return Math.abs(target - currentVelocity) <= tolerance;
	}

	/**
	 * Returns the velocity error from the last calculation cycle.
	 */
	public double getLastError ()
	{
		return lastError;
	}

	/**
	 * Returns the last calculated total control output.
	 */
	public double getLastOutput ()
	{
		return lastOutput;
	}

	public double getPTerm ()
	{
		return pTerm;
	}

	public double getITerm ()
	{
		return iTerm;
	}

	public double getDTerm ()
	{
		return dTerm;
	}

	public double getFTerm ()
	{
		return fTerm;
	}

	public double getOutputMin ()
	{
		return outputMin;
	}

	public double getOutputMax ()
	{
		return outputMax;
	}

	/**
	 * Sets output limits for calculated power.
	 *
	 * @param min Minimum output power (e.g. -1.0).
	 * @param max Maximum output power (e.g. 1.0).
	 */
	public void setOutputBounds (double min, double max)
	{
		this.outputMin = min;
		this.outputMax = max;
	}

	public double getMaxIntegral ()
	{
		return maxIntegral;
	}

	/**
	 * Sets the maximum magnitude for the integral contribution (anti-windup).
	 *
	 * @param maxIntegral Limit for iTerm contribution.
	 */
	public void setMaxIntegral (double maxIntegral)
	{
		this.maxIntegral = Math.abs(maxIntegral);
	}

	public double getTolerance ()
	{
		return tolerance;
	}

	public void setTolerance (double tolerance)
	{
		this.tolerance = Math.abs(tolerance);
	}

	public double getDerivativeFilterAlpha ()
	{
		return derivativeFilterAlpha;
	}

	public void setDerivativeFilterAlpha (double alpha)
	{
		this.derivativeFilterAlpha = MathUtil.clamp(alpha, 0.0, 1.0);
	}

	/**
	 * Resets integral accumulator.
	 */
	public void resetIntegral ()
	{
		this.integralSum = 0.0;
		this.iTerm = 0.0;
	}

	/**
	 * Resets all internal state variables (integral, last error, timing, filter).
	 */
	public void reset ()
	{
		resetIntegral();
		this.lastError = 0.0;
		this.filteredDerivative = 0.0;
		this.lastTimestampNs = 0L;
		this.pTerm = 0.0;
		this.dTerm = 0.0;
		this.fTerm = 0.0;
		this.lastOutput = 0.0;
	}
}
