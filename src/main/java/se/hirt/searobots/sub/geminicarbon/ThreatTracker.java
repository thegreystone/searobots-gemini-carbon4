package se.hirt.searobots.sub.geminicarbon;

import se.hirt.searobots.api.ExplosionEvent;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.Vec3;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

/**
 * Multi-torpedo 3D threat tracker for Gemini Carbon.
 * <p>
 * Maintains individual 3D active-sonar tracks for multi-torpedo salvos so that as soon as Torpedo
 * #1 overshoots our hull and begins receding, evasion seamlessly hands off to Torpedo #2 right
 * behind it. Uses sparse time-of-flight range verification pings rather than continuous beacons.
 */
final class ThreatTracker {

	private static final double OWN_TORP_MAX_LIFE_SEC = 258.0;
	private static final double MAX_BLIND_OUTRUN_SEC = 155.0;

	static final class OwnTorpedoFlight {
		final double launchTime;
		final double targetX;
		final double targetY;
		double predX;
		double predY;
		double vx;
		double vy;

		OwnTorpedoFlight(double launchTime, Vec3 pos, double heading, double aimX, double aimY) {
			this.launchTime = launchTime;
			this.targetX = aimX;
			this.targetY = aimY;
			this.predX = pos.x();
			this.predY = pos.y();
			double brg = Math.hypot(aimX - pos.x(), aimY - pos.y()) > 100.0
					? NavMath.bearingTo(pos.x(), pos.y(), aimX, aimY) : heading;
			this.vx = Math.sin(brg) * NavMath.TORPEDO_CRUISE_SPEED;
			this.vy = Math.cos(brg) * NavMath.TORPEDO_CRUISE_SPEED;
		}

		void step(double now, double dt) {
			if (now - launchTime < 1.2) {
				return;
			}
			double toTargetX = targetX - predX;
			double toTargetY = targetY - predY;
			double dist = Math.hypot(toTargetX, toTargetY);
			if (dist > 80.0) {
				double desiredBrg = Math.atan2(toTargetX, toTargetY);
				vx = Math.sin(desiredBrg) * NavMath.TORPEDO_CRUISE_SPEED;
				vy = Math.cos(desiredBrg) * NavMath.TORPEDO_CRUISE_SPEED;
			}
			predX += vx * dt;
			predY += vy * dt;
		}
	}

	/** Individual tracked enemy torpedo from 3D active sonar returns. */
	static final class EnemyTorpTrack {
		double x;
		double y;
		double z;
		double vx;
		double vy;
		double rawX;
		double rawY;
		double lastRange;
		double lastUpdateTime;
		boolean receding;

		EnemyTorpTrack(double x, double y, double z, double vx, double vy, double range, double now) {
			this.x = x;
			this.y = y;
			this.z = z;
			this.vx = vx;
			this.vy = vy;
			this.rawX = x;
			this.rawY = y;
			this.lastRange = range;
			this.lastUpdateTime = now;
		}

		void propagate(double dt) {
			x += vx * dt;
			y += vy * dt;
		}

		double dist3d(Vec3 ownPos) {
			return Math.hypot(Math.hypot(x - ownPos.x(), y - ownPos.y()), z - ownPos.z());
		}
	}

	/** Summary of the most dangerous incoming torpedo threat this tick, if any. */
	record ThreatAssessment(boolean active, boolean urgentTerminal, boolean matadorSnap, boolean justOvershot,
			boolean pinging, double bearing, double bearingRate, double estimatedRange, double estimatedDepth,
			double urgency) {
		static final ThreatAssessment NONE = new ThreatAssessment(false, false, false, false, false, 0.0, 0.0,
				Double.POSITIVE_INFINITY, Double.NaN, 0.0);
	}

	private final List<OwnTorpedoFlight> ownFlights = new ArrayList<>(8);
	private final List<EnemyTorpTrack> activeTracks = new ArrayList<>(6);
	private double simTime;

	private boolean trackingThreat;
	private double threatStartTime = -1e9;
	private double threatBearing;
	private double prevThreatBearing = Double.NaN;
	private double prevThreatBearingTime = -1e9;
	private double smoothedBearingRate;
	private double smoothedRawRlNoBaffle = Double.NaN;
	private double prevRawRl = Double.NaN;
	private double prevRawRlTime = -1e9;
	private double receivedDbTrend;

	private double lastActivePingScanTime = -1e9;
	private int consecutiveEmptyActiveScans;
	private double kinematicEstRange = 1800.0;
	private double lastThreatAudibleTime = -1e9;
	private double lastThreatPingTime = -1e9;
	private double clearListenAccumSec = 0.0;

	void registerOwnLaunch(Vec3 launchPos, double heading, double aimX, double aimY) {
		ownFlights.add(new OwnTorpedoFlight(simTime, launchPos, heading, aimX, aimY));
	}

	int activeOwnTorpedoCount() {
		return ownFlights.size();
	}

	boolean needsRangeCheckPing(Vec3 ownPos) {
		if (!trackingThreat) {
			return false;
		}
		double sinceAct = simTime - lastActivePingScanTime;
		if (activeTracks.isEmpty() && sinceAct >= 5.02) {
			return true;
		}
		double curR = bestClosingRange(ownPos);
		if (curR <= 560.0 && sinceAct >= 5.02) {
			return true;
		}
		if (curR <= 1150.0 && sinceAct >= 10.2) {
			return true;
		}
		return sinceAct >= 24.0 && (simTime - lastThreatAudibleTime) >= 6.5;
	}

	private double bestClosingRange(Vec3 ownPos) {
		EnemyTorpTrack best = selectPrimaryTrack(ownPos);
		if (best != null && (simTime - best.lastUpdateTime) < 15.0) {
			return Math.min(best.dist3d(ownPos), kinematicEstRange);
		}
		return kinematicEstRange;
	}

	ThreatAssessment step(
		double dt, Vec3 ownPos, double ownHeading, double ownSpeed, boolean clutchEngaged, double commandedThrottle,
		List<SonarContact> passiveContacts, List<SonarContact> activeReturns, List<ExplosionEvent> explosions) {
		simTime += dt;

		for (OwnTorpedoFlight f : ownFlights) {
			f.step(simTime, dt);
		}
		boolean enemyTorpedoExploded = false;
		if (explosions != null && !explosions.isEmpty()) {
			for (ExplosionEvent ev : explosions) {
				double ex = ownPos.x() + ev.rangeMetres() * Math.sin(ev.bearing());
				double ey = ownPos.y() + ev.rangeMetres() * Math.cos(ev.bearing());
				if (ev.ownTorpedo() && !ownFlights.isEmpty()) {
					removeClosestOwnFlight(ex, ey);
				} else if (!ev.ownTorpedo()) {
					enemyTorpedoExploded = true;
					removeClosestEnemyTrack(ex, ey);
				}
			}
		}
		Iterator<OwnTorpedoFlight> it = ownFlights.iterator();
		while (it.hasNext()) {
			if ((simTime - it.next().launchTime) > OWN_TORP_MAX_LIFE_SEC) {
				it.remove();
			}
		}

		Iterator<EnemyTorpTrack> eit = activeTracks.iterator();
		while (eit.hasNext()) {
			EnemyTorpTrack et = eit.next();
			et.propagate(dt);
			if ((simTime - et.lastUpdateTime) > 18.0) {
				eit.remove();
			}
		}

		double ownSl = 90.0 + 2.0 * Math.abs(ownSpeed);
		if (!clutchEngaged && Math.abs(commandedThrottle) < 0.02) {
			ownSl -= 15.0;
		}
		double cavSpd = NavMath.cavitationSpeedAtDepth(ownPos.z());
		if (Math.abs(ownSpeed) > cavSpd) {
			ownSl += 15.0 * Math.min(1.0, (Math.abs(ownSpeed) - cavSpd) / cavSpd);
		}
		double ownNlDb = Math.max(55.0, ownSl - 35.0);

		boolean heardThisTick = false;
		boolean sawPingThisTick = false;

		// 1. Process ALL active sonar TORPEDO returns into individual 3D tracks!
		if (activeReturns != null && !activeReturns.isEmpty()) {
			lastActivePingScanTime = simTime;
			boolean sawAnyEnemyTorp = false;
			for (SonarContact c : activeReturns) {
				if (!isTorpedoContact(c) || isLikelyOwnTorpedoActive(ownPos, c.bearing(), c.range())) {
					continue;
				}
				// Ignore spent/coasting out-of-fuel torpedoes (< 10.5 m/s active speed estimate) beyond 90m!
				if (c.estimatedSpeed() >= 0.0 && c.estimatedSpeed() < 10.5 && c.range() > 90.0) {
					continue;
				}
				if (c.range() > 4500.0) {
					continue;
				}
				sawAnyEnemyTorp = true;
				ingestActiveTorpReturn(ownPos, c);
			}
			// Only drop existing tracks if we saw another torpedo or had 2 consecutive empty scans (so a single
			// ridge-occluded ping in stern baffles NEVER prematurely drops a real chasing torpedo!)
			if (sawAnyEnemyTorp) {
				consecutiveEmptyActiveScans = 0;
				activeTracks.removeIf(t -> (simTime - t.lastUpdateTime) > 0.25);
			} else {
				consecutiveEmptyActiveScans++;
				boolean recentLaunchInBaffles = (simTime - threatStartTime) < 110.0
						&& Math.abs(NavMath.angleDiff(ownHeading, threatBearing)) > Math.toRadians(120.0);
				int requiredMisses = recentLaunchInBaffles ? 2 : 1;
				// Small torpedo echoes (-8 dB TS) beyond 1,500m or across thermoclines often miss active detection
				// even when the enemy submarine is detected — only clear when kinematicEstRange <= 1500m!
				if (consecutiveEmptyActiveScans >= requiredMisses && trackingThreat && kinematicEstRange <= 1500.0
						&& (simTime - lastThreatAudibleTime) > 4.5) {
					clearCurrentThreat();
					return ThreatAssessment.NONE;
				}
			}
			if (!activeTracks.isEmpty()) {
				EnemyTorpTrack primary = selectPrimaryTrack(ownPos);
				if (primary != null) {
					if (!trackingThreat) {
						threatStartTime = simTime;
					}
					kinematicEstRange = primary.dist3d(ownPos);
					updateBearingState(NavMath.bearingTo(ownPos.x(), ownPos.y(), primary.x, primary.y));
					lastThreatAudibleTime = simTime;
					clearListenAccumSec = 0.0;
					trackingThreat = true;
					heardThisTick = true;
				}
			}
		}

		// 2. Inspect passive TORPEDO contacts
		SonarContact bestPassiveTorp = null;
		double bestPassiveScore = Double.NEGATIVE_INFINITY;
		if (passiveContacts != null) {
			for (SonarContact c : passiveContacts) {
				if (!isTorpedoContact(c)) {
					continue;
				}
				// Ignore spent coasting windmilling torpedoes (< 11.5 m/s passive speed estimate)
				if (c.estimatedSpeed() >= 0.0 && c.estimatedSpeed() < 11.5) {
					continue;
				}
				boolean inBaffles = Math.abs(NavMath.angleDiff(ownHeading, c.bearing())) > Math.toRadians(130.0);
				double rawRl = c.signalExcess() + ownNlDb + (inBaffles ? 20.0 : 0.0);
				boolean pingPulse = rawRl > 142.0 || c.signalExcess() > 80.0;
				if (isLikelyOwnTorpedoPassive(ownPos, c.bearing(), pingPulse)) {
					continue;
				}
				double score = pingPulse ? (rawRl - 60.0) : rawRl;
				if (trackingThreat && (simTime - lastThreatAudibleTime) < 12.0) {
					score -= Math.toDegrees(Math.abs(NavMath.angleDiff(threatBearing, c.bearing()))) * 0.18;
				}
				if (score > bestPassiveScore) {
					bestPassiveScore = score;
					bestPassiveTorp = c;
				}
			}
		}

		if (bestPassiveTorp != null) {
			boolean inBaffles = Math.abs(NavMath.angleDiff(ownHeading, bestPassiveTorp.bearing())) > Math
					.toRadians(130.0);
			double rlWithBaf = bestPassiveTorp.signalExcess() + ownNlDb + (inBaffles ? 20.0 : 0.0);
			double rlNoBaf = bestPassiveTorp.signalExcess() + ownNlDb;
			boolean pingPulse = rlWithBaf > 142.0 || bestPassiveTorp.signalExcess() > 80.0;

			if (pingPulse) {
				sawPingThisTick = true;
				lastThreatPingTime = simTime;
				if (!trackingThreat) {
					kinematicEstRange = Math.pow(10.0, Math.clamp((216.0 - rlWithBaf) / 10.0, 1.85, 3.38));
				}
			} else if (!inBaffles) {
				if (!Double.isFinite(smoothedRawRlNoBaffle) || (simTime - lastThreatAudibleTime) > 15.0) {
					smoothedRawRlNoBaffle = rlNoBaf;
					prevRawRl = rlNoBaf;
					prevRawRlTime = simTime;
					receivedDbTrend = 0.0;
				} else {
					smoothedRawRlNoBaffle = 0.86 * smoothedRawRlNoBaffle + 0.14 * rlNoBaf;
					double dtDb = simTime - prevRawRlTime;
					if (dtDb >= 0.8) {
						double rawTrend = (smoothedRawRlNoBaffle - prevRawRl) / dtDb;
						receivedDbTrend = 0.68 * receivedDbTrend + 0.32 * rawTrend;
						prevRawRl = smoothedRawRlNoBaffle;
						prevRawRlTime = simTime;
					}
				}
			}

			boolean clearlyReceding = !inBaffles && Double.isFinite(smoothedRawRlNoBaffle)
					&& smoothedRawRlNoBaffle < 86.0 && receivedDbTrend < -0.60 && !pingPulse;
			// Any powered TORPEDO contact (already >= 8 dB SE in SonarModel -> >= 60.5 dB RL) is a genuine live
			// torpedo, including at 2,200..3,200m across a thermocline!
			boolean audibleEnemyTorp = pingPulse || inBaffles
					|| (Double.isFinite(smoothedRawRlNoBaffle) && smoothedRawRlNoBaffle >= 60.5 && !clearlyReceding);

			if (audibleEnemyTorp) {
				if (!trackingThreat) {
					threatStartTime = simTime;
					if (!pingPulse) {
						double refRl = Double.isFinite(smoothedRawRlNoBaffle) ? smoothedRawRlNoBaffle : rlWithBaf;
						kinematicEstRange = Math.pow(10.0, Math.clamp((122.0 - refRl) / 10.0, 2.0, 3.38));
					}
				} else if (!pingPulse && !inBaffles && activeTracks.isEmpty()
						&& Double.isFinite(smoothedRawRlNoBaffle) && ownNlDb < 76.0) {
					double passRange = Math.pow(10.0,
							Math.clamp((122.0 - smoothedRawRlNoBaffle) / 10.0, 1.9, 3.38));
					if (passRange < kinematicEstRange) {
						kinematicEstRange = 0.85 * kinematicEstRange + 0.15 * passRange;
					}
				}
				if (activeTracks.isEmpty()) {
					updateBearingState(bestPassiveTorp.bearing());
				}
				lastThreatAudibleTime = simTime;
				clearListenAccumSec = 0.0;
				trackingThreat = true;
				heardThisTick = true;
			}
		}

		if (!trackingThreat) {
			return ThreatAssessment.NONE;
		}

		// 3. Kinematically propagate range & check expiry when silent
		double awayCos = -Math.cos(NavMath.angleDiff(ownHeading, threatBearing));
		double netClosing = NavMath.TORPEDO_CRUISE_SPEED - ownSpeed * awayCos;
		if (activeTracks.isEmpty() || (simTime - lastActivePingScanTime) > 0.05) {
			kinematicEstRange = Math.max(45.0, kinematicEstRange - netClosing * dt);
		}

		if (!heardThisTick) {
			boolean threatInBaffles = Math.abs(NavMath.angleDiff(ownHeading, threatBearing)) > Math.toRadians(124.0);
			boolean selfDeafened = ownNlDb > 70.0;
			if (!threatInBaffles && !selfDeafened) {
				clearListenAccumSec += dt;
			} else if (!threatInBaffles && ownNlDb <= 84.0) {
				clearListenAccumSec += dt * 0.45;
			}
			if (enemyTorpedoExploded && activeTracks.isEmpty()) {
				clearListenAccumSec += 2.8;
			}

			boolean fuelExhausted = (simTime - threatStartTime) > MAX_BLIND_OUTRUN_SEC
					&& (simTime - lastThreatAudibleTime) > 10.0;
			if (clearListenAccumSec >= 3.2 || fuelExhausted) {
				clearCurrentThreat();
				return ThreatAssessment.NONE;
			}
		}

		EnemyTorpTrack primary = selectPrimaryTrack(ownPos);
		// If every active track is far (>480m) AND confirmed receding, clear threat immediately!
		if (!activeTracks.isEmpty() && primary != null && primary.receding && primary.dist3d(ownPos) > 480.0) {
			clearCurrentThreat();
			return ThreatAssessment.NONE;
		}

		double estRange;
		double useBearing = threatBearing;
		double useDepth = Double.NaN;
		boolean justOvershot = false;

		if (primary != null && (simTime - primary.lastUpdateTime) < 15.0) {
			double propDist = primary.dist3d(ownPos);
			estRange = primary.receding ? propDist : Math.min(propDist, Math.max(45.0, kinematicEstRange));
			useBearing = NavMath.bearingTo(ownPos.x(), ownPos.y(), primary.x, primary.y);
			useDepth = primary.z;
			justOvershot = primary.receding;
		} else {
			estRange = kinematicEstRange;
		}

		boolean recentlyPinging = sawPingThisTick || (simTime - lastThreatPingTime) < 3.0;
		boolean urgentTerminal = !justOvershot && (estRange <= 255.0
				|| (activeTracks.isEmpty() && heardThisTick && Double.isFinite(smoothedRawRlNoBaffle)
						&& smoothedRawRlNoBaffle >= 107.0));
		boolean matadorSnap = urgentTerminal && estRange <= 165.0;

		double urgency = Math.clamp(1.0 - (estRange - 200.0) / 2800.0 + (recentlyPinging ? 0.15 : 0.0), 0.20, 1.0);

		return new ThreatAssessment(true, urgentTerminal, matadorSnap, justOvershot, recentlyPinging, useBearing,
				smoothedBearingRate, estRange, useDepth, urgency);
	}

	private void ingestActiveTorpReturn(Vec3 ownPos, SonarContact c) {
		double slant = c.range();
		double tz = Double.isFinite(c.estimatedDepth()) ? c.estimatedDepth() : ownPos.z();
		double dz = tz - ownPos.z();
		double horiz = slant > Math.abs(dz) ? Math.sqrt(Math.max(0.0, slant * slant - dz * dz)) : slant;
		double tx = ownPos.x() + horiz * Math.sin(c.bearing());
		double ty = ownPos.y() + horiz * Math.cos(c.bearing());

		// Match to nearest propagated EnemyTorpTrack within 240m
		EnemyTorpTrack match = null;
		double bestDist = 240.0;
		for (EnemyTorpTrack t : activeTracks) {
			if ((simTime - t.lastUpdateTime) < 0.25) {
				continue; // Already updated by another torpedo in this same ping!
			}
			double d = Math.hypot(t.x - tx, t.y - ty);
			if (d < bestDist) {
				bestDist = d;
				match = t;
			}
		}

		if (match != null) {
			double dtAct = simTime - match.lastUpdateTime;
			if (dtAct >= 1.0 && dtAct <= 18.0) {
				double obsVx = (tx - match.rawX) / dtAct;
				double obsVy = (ty - match.rawY) / dtAct;
				double drDt = (slant - match.lastRange) / dtAct;
				double toUsX = ownPos.x() - tx;
				double toUsY = ownPos.y() - ty;
				double toUsLen = Math.max(1.0, Math.hypot(toUsX, toUsY));
				double closingAlongLos = (obsVx * toUsX + obsVy * toUsY) / toUsLen;

				double obsSpd = Math.hypot(obsVx, obsVy);
				if (obsSpd < 9.5 && slant > 95.0) {
					match.receding = true;
				} else {
					match.receding = (drDt > 2.5 && closingAlongLos < 1.0);
				}

				if (obsSpd >= 5.0 && obsSpd <= 29.0) {
					double scale = Math.min(23.5, obsSpd) / obsSpd;
					match.vx = obsVx * scale;
					match.vy = obsVy * scale;
				}
			}
			match.x = tx;
			match.y = ty;
			match.z = tz;
			match.rawX = tx;
			match.rawY = ty;
			match.lastRange = slant;
			match.lastUpdateTime = simTime;
		} else {
			double toUsBrg = NavMath.bearingTo(tx, ty, ownPos.x(), ownPos.y());
			double ivx = Math.sin(toUsBrg) * NavMath.TORPEDO_CRUISE_SPEED;
			double ivy = Math.cos(toUsBrg) * NavMath.TORPEDO_CRUISE_SPEED;
			activeTracks.add(new EnemyTorpTrack(tx, ty, tz, ivx, ivy, slant, simTime));
		}
	}

	/**
	 * Selects the closest CLOSING enemy torpedo track; only falls back to a receding track if ALL
	 * tracks are receding!
	 */
	private EnemyTorpTrack selectPrimaryTrack(Vec3 ownPos) {
		EnemyTorpTrack bestClosing = null;
		double bestClosingDist = Double.POSITIVE_INFINITY;
		EnemyTorpTrack bestAny = null;
		double bestAnyDist = Double.POSITIVE_INFINITY;

		for (EnemyTorpTrack t : activeTracks) {
			double d = t.dist3d(ownPos);
			if (d < bestAnyDist) {
				bestAnyDist = d;
				bestAny = t;
			}
			if (!t.receding && d < bestClosingDist) {
				bestClosingDist = d;
				bestClosing = t;
			}
		}
		return bestClosing != null ? bestClosing : bestAny;
	}

	private void removeClosestEnemyTrack(double ex, double ey) {
		int idx = -1;
		double best = 260.0;
		for (int i = 0; i < activeTracks.size(); i++) {
			EnemyTorpTrack t = activeTracks.get(i);
			double d = Math.hypot(t.x - ex, t.y - ey);
			if (d < best) {
				best = d;
				idx = i;
			}
		}
		if (idx >= 0) {
			activeTracks.remove(idx);
		}
	}

	private void clearCurrentThreat() {
		trackingThreat = false;
		activeTracks.clear();
		consecutiveEmptyActiveScans = 0;
		smoothedRawRlNoBaffle = Double.NaN;
		receivedDbTrend = 0.0;
		clearListenAccumSec = 0.0;
	}

	private void updateBearingState(double newBearing) {
		if (Double.isFinite(prevThreatBearing)) {
			double dt = simTime - prevThreatBearingTime;
			if (dt >= 0.15 && dt <= 4.0) {
				double rate = NavMath.angleDiff(prevThreatBearing, newBearing) / dt;
				smoothedBearingRate = 0.80 * smoothedBearingRate + 0.20 * rate;
			} else if (dt > 4.0) {
				smoothedBearingRate = 0.0;
			}
		}
		threatBearing = newBearing;
		prevThreatBearing = newBearing;
		prevThreatBearingTime = simTime;
	}

	private static boolean isTorpedoContact(SonarContact c) {
		if (c.estimatedSpeed() >= 0.0 && c.estimatedSpeed() < 10.0) {
			return false; // Spent coasting/sinking weapon
		}
		if (c.classification() == SonarContact.Classification.TORPEDO) {
			return true;
		}
		return c.classification() == SonarContact.Classification.UNKNOWN && c.estimatedSpeed() > 16.8;
	}

	private boolean isLikelyOwnTorpedoActive(Vec3 ownPos, double bearing, double measuredRange) {
		for (OwnTorpedoFlight f : ownFlights) {
			double age = simTime - f.launchTime;
			if (age < 0.0 || age > 65.0) {
				continue;
			}
			double predDist = Math.hypot(f.predX - ownPos.x(), f.predY - ownPos.y());
			if (predDist < 25.0 && measuredRange < 80.0) {
				return true;
			}
			double predBrg = NavMath.bearingTo(ownPos.x(), ownPos.y(), f.predX, f.predY);
			double brgErr = Math.abs(NavMath.angleDiff(predBrg, bearing));
			double allowedAngle = age < 8.0 ? Math.toRadians(45.0) : Math.toRadians(20.0);
			if (brgErr <= allowedAngle && Math.abs(measuredRange - predDist) <= Math.max(120.0, predDist * 0.18)) {
				return true;
			}
		}
		return false;
	}

	private boolean isLikelyOwnTorpedoPassive(Vec3 ownPos, double bearing, boolean pingPulse) {
		for (OwnTorpedoFlight f : ownFlights) {
			double age = simTime - f.launchTime;
			if (age < 0.0 || age > 30.0) {
				continue;
			}
			if (pingPulse && age < 14.0) {
				continue;
			}
			if (pingPulse && age > 22.0) {
				continue;
			}
			if (!pingPulse && age > 18.5 && receivedDbTrend > 0.12) {
				continue;
			}
			double predDist = Math.hypot(f.predX - ownPos.x(), f.predY - ownPos.y());
			if (predDist < 25.0) {
				return true;
			}
			double predBrg = NavMath.bearingTo(ownPos.x(), ownPos.y(), f.predX, f.predY);
			double brgErr = Math.abs(NavMath.angleDiff(predBrg, bearing));
			double allowedAngle = age < 7.5 ? Math.toRadians(46.0) : Math.toRadians(19.0);
			if (brgErr <= allowedAngle) {
				return true;
			}
		}
		return false;
	}

	private void removeClosestOwnFlight(double ex, double ey) {
		int bestIdx = -1;
		double bestDist = Double.POSITIVE_INFINITY;
		for (int i = 0; i < ownFlights.size(); i++) {
			OwnTorpedoFlight f = ownFlights.get(i);
			double d = Math.hypot(f.predX - ex, f.predY - ey);
			if (d < bestDist) {
				bestDist = d;
				bestIdx = i;
			}
		}
		if (bestIdx >= 0) {
			ownFlights.remove(bestIdx);
		}
	}

	void reset() {
		ownFlights.clear();
		activeTracks.clear();
		simTime = 0.0;
		clearCurrentThreat();
		prevThreatBearing = Double.NaN;
		smoothedBearingRate = 0.0;
		prevRawRl = Double.NaN;
		lastActivePingScanTime = -1e9;
		lastThreatAudibleTime = -1e9;
		lastThreatPingTime = -1e9;
	}
}
