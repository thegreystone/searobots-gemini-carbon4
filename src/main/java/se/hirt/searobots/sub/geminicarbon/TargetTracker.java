package se.hirt.searobots.sub.geminicarbon;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.ContactEstimate;
import se.hirt.searobots.api.ExplosionEvent;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.Vec3;

import java.util.List;

/**
 * Multi-modal Extended Kalman Filter (EKF) and bearing-ray estimator for tracking an enemy
 * submarine in 3D.
 * <p>
 * Fuses:
 * <ul>
 * <li>Active sonar 3D returns (2% slant-range error, vertical depth estimate, and inter-fix
 * finite-difference velocity)</li>
 * <li>Torpedo proximity-fuse hull-hit {@link ExplosionEvent}s (exact detonation locus)</li>
 * <li>Passive sonar bearing lines (including high-SNR active-ping transients &gt; 90 dB with 0.3&deg;
 * bearing precision)</li>
 * <li>Engine TMA range/heading estimates and blade-rate speed estimates</li>
 * <li>Physical terrain &amp; battle-area constraints (submarines cannot enter land or leave bounds)</li>
 * </ul>
 */
final class TargetTracker {

	private static final double PROCESS_ACCEL_SIGMA = 0.65; // m/s^2 target maneuver allowance
	private static final double VELOCITY_DECAY = 0.004; // gentle reversion when unobserved
	private static final double PASSIVE_BEARING_UPDATE_INTERVAL = 1.6; // seconds (decorrelate 20s noise)
	private static final double PASSIVE_RANGE_UPDATE_INTERVAL = 3.5; // seconds
	private static final double TRACK_EXPIRE_SECONDS = 135.0;

	private final TerrainMap terrain;
	private final BattleArea battleArea;
	private final double maxSubSpeed;

	// State vector [x, y, vx, vy] and 4x4 symmetric covariance P (row-major)
	private boolean hasPositionFix;
	private double x;
	private double y;
	private double vx;
	private double vy;
	private final double[] p = new double[16];
	private final double[] scratchAp = new double[16];
	private final double[] scratchNextP = new double[16];
	private final double[] scratchH = new double[4];
	private final double[] scratchK = new double[4];

	// Vertical state
	private double z = -190.0;
	private double vz = 0.0;
	private double zSigma = 90.0;
	private boolean hasDepthFix;

	// High-accuracy anchor history for finite-difference velocity estimation
	private boolean hasHardAnchor;
	private boolean hasHardVelocityFix;
	private double prevHardX;
	private double prevHardY;
	private double prevHardZ;
	private double prevHardTime = -1e9;

	// Bearing-only state (available even before any range fix)
	private boolean hasBearing;
	private double latestBearing;
	private double latestBearingSigma = Math.toRadians(10.0);
	private double smoothedBearingRate;
	private double prevBearing = Double.NaN;
	private double prevBearingTime = -1e9;
	private double latestMeasuredSpeed = -1.0;
	private double latestSolutionQuality = 0.0;

	// Timestamps & enemy behavioral cues
	private double simTime;
	private double lastContactTime = -1e9;
	private double lastRangedFixTime = -1e9;
	private double lastHardFixTime = -1e9;
	private double lastPassiveBearingUpdateTime = -1e9;
	private double lastPassiveRangeUpdateTime = -1e9;
	private double lastEnemyPingTime = -1e9;
	private int confirmedHitsOnEnemy;

	TargetTracker(TerrainMap terrain, BattleArea battleArea, double maxSubSpeed) {
		this.terrain = terrain;
		this.battleArea = battleArea;
		this.maxSubSpeed = maxSubSpeed;
	}

	void step(
		double dt, Vec3 ownPos, double ownHeading, double ownNlDb, int hpDropThisTick,
		List<SonarContact> passiveContacts, List<SonarContact> activeReturns, List<ExplosionEvent> explosions) {
		simTime += dt;

		// 1. Time propagation of EKF state
		if (hasPositionFix) {
			predictEkf(dt);
			constrainToNavigableWater();
			z = Math.clamp(z + vz * dt, -420.0, -18.0);
			vz *= Math.exp(-0.08 * dt);
			zSigma = Math.min(130.0, Math.hypot(zSigma, 1.8 * dt));
		}

		// 2. Expire completely stale contact
		if ((hasPositionFix || hasBearing) && (simTime - lastContactTime) > TRACK_EXPIRE_SECONDS) {
			reset();
		}

		// 3. Ingest explosion hull-hit evidence (if a torpedo hit a submarine and WE didn't lose HP!)
		if (explosions != null && !explosions.isEmpty()) {
			for (ExplosionEvent ev : explosions) {
				if (ev.submarineHit() && hpDropThisTick <= 0 && ev.rangeMetres() > 90.0) {
					double ex = ownPos.x() + ev.rangeMetres() * Math.sin(ev.bearing());
					double ey = ownPos.y() + ev.rangeMetres() * Math.cos(ev.bearing());
					confirmedHitsOnEnemy++;
					ingestHardFix(ex, ey, Double.NaN, 26.0, Double.NaN, -1.0, 0.98);
				}
			}
		}

		// 4. Select best non-torpedo active return
		SonarContact bestActive = selectBestSubContact(activeReturns, true);
		if (bestActive != null) {
			lastContactTime = simTime;
			latestBearing = bestActive.bearing();
			latestBearingSigma = Math.max(Math.toRadians(0.4), bestActive.bearingUncertainty());
			hasBearing = true;
			if (bestActive.estimatedSpeed() >= 0.0) {
				latestMeasuredSpeed = bestActive.estimatedSpeed();
			}
			latestSolutionQuality = Math.max(latestSolutionQuality, bestActive.solutionQuality());

			double slantRange = bestActive.range();
			double estZ = bestActive.estimatedDepth();
			double useZ = Double.isFinite(estZ) ? Math.clamp(estZ, -500.0, -8.0) : z;
			double dz = useZ - ownPos.z();
			double horizRange = slantRange > Math.abs(dz)
					? Math.sqrt(Math.max(0.0, slantRange * slantRange - dz * dz)) : slantRange * 0.98;
			double fx = ownPos.x() + horizRange * Math.sin(bestActive.bearing());
			double fy = ownPos.y() + horizRange * Math.cos(bestActive.bearing());
			double posErr = Math.max(18.0,
					Math.hypot(bestActive.rangeUncertainty(), horizRange * Math.sin(latestBearingSigma)));

			ingestHardFix(fx, fy, Double.isFinite(estZ) ? useZ : Double.NaN, posErr, bestActive.estimatedHeading(),
					bestActive.estimatedSpeed(), Math.max(0.92, bestActive.solutionQuality()));
		}

		// 5. Select best non-torpedo passive contact
		SonarContact bestPassive = selectBestSubContact(passiveContacts, false);
		if (bestPassive != null) {
			lastContactTime = simTime;
			updateBearingRate(bestPassive.bearing());
			latestBearing = bestPassive.bearing();
			latestBearingSigma = Math.max(Math.toRadians(0.35), bestPassive.bearingUncertainty());
			hasBearing = true;
			latestSolutionQuality = bestPassive.solutionQuality();

			if (bestPassive.estimatedSpeed() >= 0.0) {
				latestMeasuredSpeed = bestPassive.estimatedSpeed();
			}

			// Detect enemy active sonar ping (220 dB source level produces raw RL > 124 dB even when our own
			// self-noise is 72 dB at 8 m/s or across a thermocline, whereas sub screw noise is < 105 dB RL!)
			boolean inBaffles = Math.abs(NavMath.angleDiff(ownHeading, bestPassive.bearing())) > Math.toRadians(130.0);
			double rawRl = bestPassive.signalExcess() + ownNlDb + (inBaffles ? 20.0 : 0.0);
			boolean enemyPingSpike = rawRl > 124.0 || bestPassive.signalExcess() > 54.0;
			if (enemyPingSpike) {
				lastEnemyPingTime = simTime;
			}

			// Physical upper bound on enemy range from one-way 220 dB ping transmission loss:
			// TL = 220 - rawRl >= 20*log10(R) + 0.001*R (thermoclines/ridges only INCREASE TL, so R <= rMaxPing!)
			double pingFreeSpaceMaxR = enemyPingSpike
					? solveOneWayFreeSpaceRange(Math.max(44.0, 220.0 - rawRl + 4.5)) : Double.NaN;

			// If we have no position fix yet, initialize a tentative EKF hypothesis once range is plausible
			if (!hasPositionFix) {
				initializeFromPassive(ownPos, bestPassive, pingFreeSpaceMaxR);
			} else {
				// Bearing update: fast on enemy ping spike, throttled otherwise
				double minBrgInterval = enemyPingSpike ? 0.55 : PASSIVE_BEARING_UPDATE_INTERVAL;
				if ((simTime - lastPassiveBearingUpdateTime) >= minBrgInterval) {
					double sigmaB = enemyPingSpike ? Math.toRadians(1.0)
							: Math.max(Math.toRadians(1.2), latestBearingSigma * 1.35);
					ekfUpdateBearing(ownPos.x(), ownPos.y(), bestPassive.bearing(), sigmaB);
					lastPassiveBearingUpdateTime = simTime;
				}

				// If enemy pinged and our stale EKF range is way beyond the physical free-space upper bound
				// (e.g., radial head-on charge in sol-6-1-g04), pull EKF range inward immediately!
				if (enemyPingSpike && Double.isFinite(pingFreeSpaceMaxR) && (simTime - lastHardFixTime) > 13.0) {
					double curDist = Math.hypot(x - ownPos.x(), y - ownPos.y());
					if (curDist > pingFreeSpaceMaxR * 1.14) {
						double estPingR = Math.max(250.0, pingFreeSpaceMaxR * 0.85);
						ekfUpdateRange(ownPos.x(), ownPos.y(), estPingR, Math.max(220.0, estPingR * 0.24));
						lastRangedFixTime = simTime;
					}
				}

				// Passive TMA range update: only when TMA has real geometry and reasonable uncertainty
				if (bestPassive.range() > 50.0 && Double.isFinite(bestPassive.rangeUncertainty())
						&& bestPassive.rangeUncertainty() < Double.MAX_VALUE
						&& bestPassive.solutionQuality() >= 0.24
						&& (simTime - lastPassiveRangeUpdateTime) >= PASSIVE_RANGE_UPDATE_INTERVAL) {
					double sigmaR = Math.max(120.0, bestPassive.rangeUncertainty() * 1.25);
					// Never let a coarse passive range corrupt a very recent (<18s) active/explosion fix
					if ((simTime - lastHardFixTime) > 18.0 || sigmaR < positionSigma() * 0.9) {
						ekfUpdateRange(ownPos.x(), ownPos.y(), bestPassive.range(), sigmaR);
						lastRangedFixTime = simTime;
						lastPassiveRangeUpdateTime = simTime;
					}
				}

				// Motion update from TMA heading + blade-rate speed
				if (Double.isFinite(bestPassive.estimatedHeading()) && bestPassive.estimatedSpeed() >= 0.0
						&& bestPassive.solutionQuality() > 0.52) {
					double spd = Math.min(maxSubSpeed, bestPassive.estimatedSpeed());
					double hdg = bestPassive.estimatedHeading();
					double velSigma = Math.max(1.8, 5.0 * (1.0 - bestPassive.solutionQuality()));
					ekfUpdateVelocity(spd * Math.sin(hdg), spd * Math.cos(hdg), velSigma);
				} else if (bestPassive.estimatedSpeed() >= 0.0 && bestPassive.signalExcess() > 14.0) {
					// Nudge speed magnitude if our current estimate is near zero while target screw is fast
					nudgeSpeedMagnitude(Math.min(maxSubSpeed, bestPassive.estimatedSpeed()), dt);
				}
			}
			constrainToNavigableWater();
		}
	}

	private SonarContact selectBestSubContact(List<SonarContact> contacts, boolean active) {
		if (contacts == null || contacts.isEmpty()) {
			return null;
		}
		SonarContact best = null;
		double bestScore = Double.NEGATIVE_INFINITY;
		for (SonarContact c : contacts) {
			if (c.classification() == SonarContact.Classification.TORPEDO) {
				continue;
			}
			if (!active && c.estimatedSpeed() > maxSubSpeed + 1.8) {
				continue; // Too fast to be a submarine
			}
			double score = c.signalExcess() + c.solutionQuality() * 25.0;
			if (hasBearing && (simTime - lastContactTime) < 25.0) {
				double dBrg = Math.abs(NavMath.angleDiff(latestBearing, c.bearing()));
				score -= Math.toDegrees(dBrg) * 0.35;
			}
			if (score > bestScore) {
				bestScore = score;
				best = c;
			}
		}
		return best;
	}

	private void ingestHardFix(
		double fx, double fy, double fz, double posSigma, double repHeading, double repSpeed, double quality) {
		double[] clamped = NavMath.clampInsideBattleArea(battleArea, fx, fy, 40.0);
		fx = clamped[0];
		fy = clamped[1];

		// Finite-difference velocity from previous hard fix if separated by [2.0s, 55.0s]
		double obsVx = Double.NaN;
		double obsVy = Double.NaN;
		double dtHard = simTime - prevHardTime;
		if (hasHardAnchor && dtHard >= 2.0 && dtHard <= 55.0) {
			double rawVx = (fx - prevHardX) / dtHard;
			double rawVy = (fy - prevHardY) / dtHard;
			double rawSpd = Math.hypot(rawVx, rawVy);
			if (rawSpd <= maxSubSpeed + 3.5) {
				if (rawSpd > maxSubSpeed) {
					double s = maxSubSpeed / rawSpd;
					rawVx *= s;
					rawVy *= s;
				}
				obsVx = rawVx;
				obsVy = rawVy;
				hasHardVelocityFix = true;
			}
			if (Double.isFinite(fz) && Double.isFinite(prevHardZ)) {
				double rawVz = Math.clamp((fz - prevHardZ) / dtHard, -5.0, 5.0);
				vz = 0.5 * vz + 0.5 * rawVz;
			}
		}

		double innovDist = hasPositionFix ? Math.hypot(fx - x, fy - y) : 0.0;
		boolean staleOrDiverged = hasPositionFix
				&& (innovDist > Math.max(360.0, 3.5 * posSigma) || positionSigma() > 1200.0);

		if (!hasPositionFix || staleOrDiverged) {
			double initVx = hasPositionFix ? vx * 0.5 : 0.0;
			double initVy = hasPositionFix ? vy * 0.5 : 0.0;
			if (Double.isFinite(obsVx)) {
				initVx = obsVx;
				initVy = obsVy;
			} else if (Double.isFinite(repHeading) && repSpeed >= 0.0) {
				double spd = Math.min(maxSubSpeed, repSpeed);
				initVx = spd * Math.sin(repHeading);
				initVy = spd * Math.cos(repHeading);
			}
			initEkf(fx, fy, initVx, initVy, posSigma, Double.isFinite(obsVx) ? 2.2 : 5.5);
		} else {
			ekfUpdatePosition(fx, fy, posSigma);
			if (Double.isFinite(obsVx)) {
				double velErr = Math.max(1.4, Math.hypot(posSigma, 25.0) / Math.max(3.0, dtHard));
				ekfUpdateVelocity(obsVx, obsVy, velErr);
			} else if (Double.isFinite(repHeading) && repSpeed >= 0.0) {
				double spd = Math.min(maxSubSpeed, repSpeed);
				ekfUpdateVelocity(spd * Math.sin(repHeading), spd * Math.cos(repHeading), 3.0);
			}
		}

		if (Double.isFinite(fz)) {
			z = hasDepthFix ? (0.25 * z + 0.75 * fz) : fz;
			zSigma = Math.max(8.0, posSigma * 0.8);
			hasDepthFix = true;
		}

		prevHardX = fx;
		prevHardY = fy;
		prevHardZ = Double.isFinite(fz) ? fz : Double.NaN;
		prevHardTime = simTime;
		hasHardAnchor = true;
		lastHardFixTime = simTime;
		lastRangedFixTime = simTime;
		latestSolutionQuality = Math.max(latestSolutionQuality, quality);
		constrainToNavigableWater();
	}

	private static double solveOneWayFreeSpaceRange(double targetTlDb) {
		double lo = 120.0;
		double hi = 11000.0;
		for (int i = 0; i < 18; i++) {
			double mid = 0.5 * (lo + hi);
			double tl = 20.0 * Math.log10(mid) + 0.001 * mid;
			if (tl < targetTlDb) {
				lo = mid;
			} else {
				hi = mid;
			}
		}
		return 0.5 * (lo + hi);
	}

	private void initializeFromPassive(Vec3 ownPos, SonarContact c, double pingFreeSpaceMaxR) {
		boolean usableRange = c.range() > 80.0 && Double.isFinite(c.rangeUncertainty())
				&& c.rangeUncertainty() < Double.MAX_VALUE && c.solutionQuality() >= 0.18;
		double r;
		double sigmaPos;
		if (usableRange) {
			r = Math.clamp(c.range(), 180.0, 9500.0);
			if (Double.isFinite(pingFreeSpaceMaxR) && r > pingFreeSpaceMaxR * 1.15) {
				r = Math.clamp(pingFreeSpaceMaxR * 0.82, 250.0, 8500.0);
			}
			sigmaPos = Math.clamp(c.rangeUncertainty(), 200.0, 2600.0);
		} else if (Double.isFinite(pingFreeSpaceMaxR)) {
			r = Math.clamp(pingFreeSpaceMaxR * 0.78, 400.0, 6800.0);
			sigmaPos = Math.clamp(r * 0.34, 350.0, 1800.0);
		} else {
			return;
		}
		double ix = ownPos.x() + r * Math.sin(c.bearing());
		double iy = ownPos.y() + r * Math.cos(c.bearing());
		double[] clamped = NavMath.clampInsideBattleArea(battleArea, ix, iy, 120.0);
		double ivx = 0.0;
		double ivy = 0.0;
		if (Double.isFinite(c.estimatedHeading()) && c.estimatedSpeed() >= 0.0) {
			double spd = Math.min(maxSubSpeed, c.estimatedSpeed());
			ivx = spd * Math.sin(c.estimatedHeading());
			ivy = spd * Math.cos(c.estimatedHeading());
		}
		initEkf(clamped[0], clamped[1], ivx, ivy, sigmaPos, 6.5);
		lastRangedFixTime = simTime;
		lastPassiveRangeUpdateTime = simTime;
		lastPassiveBearingUpdateTime = simTime;
	}

	private void initEkf(double ix, double iy, double ivx, double ivy, double posSigma, double velSigma) {
		x = ix;
		y = iy;
		vx = ivx;
		vy = ivy;
		for (int i = 0; i < 16; i++) {
			p[i] = 0.0;
		}
		double pv = posSigma * posSigma;
		double vv = velSigma * velSigma;
		p[0] = pv;
		p[5] = pv;
		p[10] = vv;
		p[15] = vv;
		hasPositionFix = true;
	}

	private void predictEkf(double dt) {
		x += vx * dt;
		y += vy * dt;
		double decay = Math.exp(-VELOCITY_DECAY * dt);
		vx *= decay;
		vy *= decay;

		// P = F P F^T + Q where F = [[I, dt*I], [0, I]]
		double p00 = p[0] + dt * (p[2] + p[8]) + dt * dt * p[10];
		double p01 = p[1] + dt * (p[3] + p[9]) + dt * dt * p[11];
		double p02 = p[2] + dt * p[10];
		double p03 = p[3] + dt * p[11];

		double p11 = p[5] + dt * (p[6] + p[13]) + dt * dt * p[15];
		double p12 = p[6] + dt * p[14];
		double p13 = p[7] + dt * p[15];

		double qAcc = PROCESS_ACCEL_SIGMA * PROCESS_ACCEL_SIGMA;
		double dt2 = dt * dt;
		double dt3 = dt2 * dt * 0.5;
		double dt4 = dt2 * dt2 * 0.25;

		p[0] = Math.min(1.6e7, p00 + qAcc * dt4);
		p[1] = p01;
		p[2] = p02 + qAcc * dt3;
		p[3] = p03;

		p[4] = p01;
		p[5] = Math.min(1.6e7, p11 + qAcc * dt4);
		p[6] = p12;
		p[7] = p13 + qAcc * dt3;

		p[8] = p[2];
		p[9] = p[6];
		p[10] = Math.min(85.0, p[10] + qAcc * dt2);
		p[11] = p[11];

		p[12] = p[3];
		p[13] = p[7];
		p[14] = p[11];
		p[15] = Math.min(85.0, p[15] + qAcc * dt2);
		enforceSpdCovariance();
	}

	private void ekfUpdatePosition(double mx, double my, double sigma) {
		double r = sigma * sigma;
		scalarUpdate(1.0, 0.0, 0.0, 0.0, mx - x, r);
		scalarUpdate(0.0, 1.0, 0.0, 0.0, my - y, r);
		clampVelocityMagnitude();
	}

	private void ekfUpdateVelocity(double mvx, double mvy, double sigmaV) {
		double r = sigmaV * sigmaV;
		scalarUpdate(0.0, 0.0, 1.0, 0.0, mvx - vx, r);
		scalarUpdate(0.0, 0.0, 0.0, 1.0, mvy - vy, r);
		clampVelocityMagnitude();
	}

	private void ekfUpdateBearing(double ox, double oy, double measBearing, double sigmaB) {
		double dx = x - ox;
		double dy = y - oy;
		double rSq = dx * dx + dy * dy;
		if (rSq < 900.0) {
			return;
		}
		double predBearing = NavMath.bearingTo(ox, oy, x, y);
		double innovation = NavMath.angleDiff(predBearing, measBearing);
		// bearing = atan2(dx, dy) => d(bearing)/dx = dy / rSq, d(bearing)/dy = -dx / rSq
		double hx = dy / rSq;
		double hy = -dx / rSq;
		scalarUpdate(hx, hy, 0.0, 0.0, innovation, sigmaB * sigmaB);
		clampVelocityMagnitude();
	}

	private void ekfUpdateRange(double ox, double oy, double measRange, double sigmaR) {
		double dx = x - ox;
		double dy = y - oy;
		double r = Math.hypot(dx, dy);
		if (r < 20.0) {
			return;
		}
		double hx = dx / r;
		double hy = dy / r;
		scalarUpdate(hx, hy, 0.0, 0.0, measRange - r, sigmaR * sigmaR);
		clampVelocityMagnitude();
	}

	private void scalarUpdate(double h0, double h1, double h2, double h3, double innovation, double measVar) {
		double ph0 = p[0] * h0 + p[1] * h1 + p[2] * h2 + p[3] * h3;
		double ph1 = p[4] * h0 + p[5] * h1 + p[6] * h2 + p[7] * h3;
		double ph2 = p[8] * h0 + p[9] * h1 + p[10] * h2 + p[11] * h3;
		double ph3 = p[12] * h0 + p[13] * h1 + p[14] * h2 + p[15] * h3;

		double rVar = Math.max(1e-6, measVar);
		double s = h0 * ph0 + h1 * ph1 + h2 * ph2 + h3 * ph3 + rVar;
		if (!Double.isFinite(s) || s <= 0.0) {
			return;
		}
		double invS = 1.0 / s;
		double k0 = ph0 * invS;
		double k1 = ph1 * invS;
		double k2 = ph2 * invS;
		double k3 = ph3 * invS;

		x += k0 * innovation;
		y += k1 * innovation;
		vx += k2 * innovation;
		vy += k3 * innovation;

		// True 4x4 Joseph-stabilized SPD covariance update: P <- (I - K H) P (I - K H)^T + K R K^T
		scratchH[0] = h0;
		scratchH[1] = h1;
		scratchH[2] = h2;
		scratchH[3] = h3;
		scratchK[0] = k0;
		scratchK[1] = k1;
		scratchK[2] = k2;
		scratchK[3] = k3;
		for (int r = 0; r < 4; r++) {
			for (int c = 0; c < 4; c++) {
				double sum = 0.0;
				for (int m = 0; m < 4; m++) {
					double aRm = (r == m ? 1.0 : 0.0) - scratchK[r] * scratchH[m];
					sum += aRm * p[m * 4 + c];
				}
				scratchAp[r * 4 + c] = sum;
			}
		}
		for (int r = 0; r < 4; r++) {
			for (int c = r; c < 4; c++) {
				double sum = 0.0;
				for (int m = 0; m < 4; m++) {
					double aCm = (c == m ? 1.0 : 0.0) - scratchK[c] * scratchH[m];
					sum += scratchAp[r * 4 + m] * aCm;
				}
				double val = sum + scratchK[r] * scratchK[c] * rVar;
				scratchNextP[r * 4 + c] = val;
				scratchNextP[c * 4 + r] = val;
			}
		}
		System.arraycopy(scratchNextP, 0, p, 0, 16);
		enforceSpdCovariance();

		if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(vx) || !Double.isFinite(vy)) {
			reset();
		}
	}

	private void enforceSpdCovariance() {
		for (int i = 0; i < 4; i++) {
			double minDiag = i < 2 ? 25.0 : 0.05;
			double maxDiag = i < 2 ? 1.6e7 : 85.0;
			double d = p[i * 4 + i];
			if (!Double.isFinite(d) || d < minDiag) {
				p[i * 4 + i] = minDiag;
			} else if (d > maxDiag) {
				p[i * 4 + i] = maxDiag;
			}
		}
		for (int r = 0; r < 4; r++) {
			for (int c = r + 1; c < 4; c++) {
				double avg = 0.5 * (p[r * 4 + c] + p[c * 4 + r]);
				if (!Double.isFinite(avg)) {
					avg = 0.0;
				}
				double bound = 0.94 * Math.sqrt(p[r * 4 + r] * p[c * 4 + c]);
				double clamped = Math.clamp(avg, -bound, bound);
				p[r * 4 + c] = clamped;
				p[c * 4 + r] = clamped;
			}
		}
	}

	private void clampVelocityMagnitude() {
		double spd = Math.hypot(vx, vy);
		double cap = maxSubSpeed + 0.8;
		if (spd > cap) {
			double scale = cap / spd;
			vx *= scale;
			vy *= scale;
		}
	}

	private void nudgeSpeedMagnitude(double observedSpeed, double dt) {
		double curSpd = Math.hypot(vx, vy);
		if (curSpd > 1.2) {
			double blended = curSpd + (observedSpeed - curSpd) * Math.min(1.0, 0.35 * dt);
			double scale = blended / curSpd;
			vx *= scale;
			vy *= scale;
		}
	}

	private void constrainToNavigableWater() {
		if (!hasPositionFix) {
			return;
		}
		double[] bounded = NavMath.clampInsideBattleArea(battleArea, x, y, 60.0);
		if (bounded[0] != x || bounded[1] != y) {
			// Reflect outward velocity component inward
			double nx = x - bounded[0];
			double ny = y - bounded[1];
			double nl = Math.hypot(nx, ny);
			if (nl > 1e-3) {
				nx /= nl;
				ny /= nl;
				double outVel = vx * nx + vy * ny;
				if (outVel > 0.0) {
					vx -= 1.2 * outVel * nx;
					vy -= 1.2 * outVel * ny;
				}
			}
			x = bounded[0];
			y = bounded[1];
		}

		if (terrain != null) {
			double floor = terrain.elevationAt(x, y);
			if (floor > -28.0) {
				// Target cannot be inside an island/shoal; nudge toward deepest neighboring point
				double bestX = x;
				double bestY = y;
				double bestFloor = floor;
				for (double rad = 80.0; rad <= 320.0 && bestFloor > -35.0; rad += 80.0) {
					for (int deg = 0; deg < 360; deg += 45) {
						double b = Math.toRadians(deg);
						double tx = x + Math.sin(b) * rad;
						double ty = y + Math.cos(b) * rad;
						if (battleArea != null && !battleArea.contains(tx, ty)) {
							continue;
						}
						double tf = terrain.elevationAt(tx, ty);
						if (tf < bestFloor) {
							bestFloor = tf;
							bestX = tx;
							bestY = ty;
						}
					}
				}
				x = bestX;
				y = bestY;
			}
			double localFloor = terrain.elevationAt(x, y);
			if (z < localFloor + 18.0) {
				z = Math.min(-18.0, localFloor + 25.0);
			}
		}
	}

	private void updateBearingRate(double bearing) {
		if (Double.isFinite(prevBearing)) {
			double dt = simTime - prevBearingTime;
			if (dt >= 0.4 && dt <= 6.0) {
				double rate = NavMath.angleDiff(prevBearing, bearing) / dt;
				smoothedBearingRate = 0.82 * smoothedBearingRate + 0.18 * rate;
			} else if (dt > 6.0) {
				smoothedBearingRate = 0.0;
			}
		}
		prevBearing = bearing;
		prevBearingTime = simTime;
	}

	void reset() {
		hasPositionFix = false;
		hasHardAnchor = false;
		hasHardVelocityFix = false;
		hasDepthFix = false;
		hasBearing = false;
		vx = 0.0;
		vy = 0.0;
		vz = 0.0;
		z = -190.0;
		zSigma = 90.0;
		prevBearing = Double.NaN;
		smoothedBearingRate = 0.0;
		latestMeasuredSpeed = -1.0;
		latestSolutionQuality = 0.0;
	}

	boolean hasVelocityEstimate() {
		if (!hasPositionFix) {
			return false;
		}
		if (hasHardVelocityFix && (simTime - lastHardFixTime) <= 38.0) {
			return true;
		}
		return latestSolutionQuality >= 0.48 && Math.hypot(vx, vy) > 0.8;
	}

	boolean hasPositionFix() {
		return hasPositionFix;
	}

	boolean hasBearing() {
		return hasBearing;
	}

	double x() {
		return x;
	}

	double y() {
		return y;
	}

	double z() {
		return z;
	}

	double vx() {
		return vx;
	}

	double vy() {
		return vy;
	}

	double vz() {
		return vz;
	}

	double speed() {
		double ekfSpd = Math.hypot(vx, vy);
		if (ekfSpd > 0.5) {
			return ekfSpd;
		}
		return latestMeasuredSpeed >= 0.0 ? Math.min(maxSubSpeed, latestMeasuredSpeed) : 0.0;
	}

	double heading() {
		if (Math.hypot(vx, vy) > 0.6) {
			return NavMath.normalizeAngle(Math.atan2(vx, vy));
		}
		return Double.NaN;
	}

	double latestBearing() {
		return latestBearing;
	}

	double bearingRate() {
		return smoothedBearingRate;
	}

	double secondsSinceContact() {
		return simTime - lastContactTime;
	}

	double secondsSinceFix() {
		return simTime - lastRangedFixTime;
	}

	double secondsSinceHardFix() {
		return simTime - lastHardFixTime;
	}

	boolean enemyRecentlyPinged(double windowSeconds) {
		return (simTime - lastEnemyPingTime) <= windowSeconds;
	}

	int confirmedHitsOnEnemy() {
		return confirmedHitsOnEnemy;
	}

	/**
	 * 1-sigma radial position uncertainty (metres), derived from the largest eigenvalue of the 2x2
	 * position covariance block.
	 */
	double positionSigma() {
		if (!hasPositionFix) {
			return 4000.0;
		}
		double trace = p[0] + p[5];
		double diff = p[0] - p[5];
		double maxEig = 0.5 * (trace + Math.hypot(diff, 2.0 * p[1]));
		return Math.sqrt(Math.max(25.0, maxEig));
	}

	double confidence() {
		if (!hasPositionFix) {
			return hasBearing ? 0.15 : 0.0;
		}
		double sigma = positionSigma();
		double posConf = 1.0 / (1.0 + sigma / 280.0);
		double ageDecay = Math.exp(-Math.max(0.0, secondsSinceContact()) / 45.0);
		return Math.clamp(posConf * ageDecay, 0.05, 0.99);
	}

	Vec3 predictPosition(double secondsAhead) {
		double px = x + vx * secondsAhead;
		double py = y + vy * secondsAhead;
		double[] bounded = NavMath.clampInsideBattleArea(battleArea, px, py, 70.0);
		double pz = Math.clamp(z + vz * Math.min(secondsAhead, 15.0), -390.0, -20.0);
		if (terrain != null) {
			double f = terrain.elevationAt(bounded[0], bounded[1]);
			if (pz < f + 22.0) {
				pz = Math.min(-18.0, f + 25.0);
			}
		}
		return new Vec3(bounded[0], bounded[1], pz);
	}

	ContactEstimate toContactEstimate() {
		double aliveBelief = Math.clamp(1.0 - Math.max(0.0, secondsSinceContact()) / TRACK_EXPIRE_SECONDS, 0.1, 1.0);
		double conf = confidence();
		double uncRadius = Math.min(5000.0, positionSigma() * 2.0);
		double hdg = heading();
		double spd = Math.hypot(vx, vy) > 0.5 ? Math.hypot(vx, vy) : latestMeasuredSpeed;
		return new ContactEstimate(x, y, conf, aliveBelief, uncRadius, hdg, spd, "enemy");
	}
}
