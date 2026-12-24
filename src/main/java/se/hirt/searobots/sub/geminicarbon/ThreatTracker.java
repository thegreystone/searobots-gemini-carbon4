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
	private static final double MAX_BLIND_OUTRUN_SEC = 225.0;

	static final class OwnTorpedoFlight {
		final double launchTime;
		final double launchX;
		final double launchY;
		final double targetX;
		final double targetY;
		final double searchAnchorX;
		final double searchAnchorY;
		final double flightToTargetSec;
		double predX;
		double predY;
		double vx;
		double vy;

		OwnTorpedoFlight(double launchTime, Vec3 pos, double heading, double aimX, double aimY) {
			this.launchTime = launchTime;
			this.launchX = pos.x();
			this.launchY = pos.y();
			this.targetX = aimX;
			this.targetY = aimY;
			this.predX = pos.x();
			this.predY = pos.y();
			double dx = aimX - pos.x();
			double dy = aimY - pos.y();
			double d = Math.hypot(dx, dy);
			double brg = d > 100.0 ? NavMath.bearingTo(pos.x(), pos.y(), aimX, aimY) : heading;
			double dirX = Math.sin(brg);
			double dirY = Math.cos(brg);
			this.searchAnchorX = aimX + dirX * 250.0;
			this.searchAnchorY = aimY + dirY * 250.0;
			this.flightToTargetSec = Math.max(8.0, d / NavMath.TORPEDO_CRUISE_SPEED);
			this.vx = dirX * NavMath.TORPEDO_CRUISE_SPEED;
			this.vy = dirY * NavMath.TORPEDO_CRUISE_SPEED;
		}

		void step(double now, double dt) {
			double age = now - launchTime;
			if (age < 1.2) {
				return;
			}
			if (age >= flightToTargetSec + 2.0) {
				// Torpedo has reached target zone and enters downrange search orbit around searchAnchor
				predX += (searchAnchorX - predX) * Math.min(1.0, 0.25 * dt);
				predY += (searchAnchorY - predY) * Math.min(1.0, 0.25 * dt);
				return;
			}
			double toTargetX = targetX - predX;
			double toTargetY = targetY - predY;
			double dist = Math.hypot(toTargetX, toTargetY);
			if (dist > 70.0) {
				double desiredBrg = Math.atan2(toTargetX, toTargetY);
				vx = Math.sin(desiredBrg) * NavMath.TORPEDO_CRUISE_SPEED;
				vy = Math.cos(desiredBrg) * NavMath.TORPEDO_CRUISE_SPEED;
				predX += vx * dt;
				predY += vy * dt;
			}
		}

		double searchRadiusAt(double now) {
			double over = (now - launchTime) - flightToTargetSec;
			return over <= 0.0 ? 180.0 : Math.min(1180.0, 260.0 + 12.0 * over);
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
	private final boolean[] claimedOwnContact = new boolean[32];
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

	boolean isNearOwnTorpedoSearchZone(double x, double y, double minMargin) {
		for (OwnTorpedoFlight f : ownFlights) {
			double age = simTime - f.launchTime;
			if (age > 12.0 && age <= OWN_TORP_MAX_LIFE_SEC) {
				if (Math.hypot(x - f.predX, y - f.predY) < minMargin
						|| Math.hypot(x - f.searchAnchorX, y - f.searchAnchorY) < minMargin) {
					return true;
				}
			}
		}
		return false;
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
			return best.dist3d(ownPos);
		}
		return kinematicEstRange;
	}

	ThreatAssessment step(
		double dt, Vec3 ownPos, double ownHeading, double ownSpeed, boolean clutchEngaged, double commandedThrottle,
		double knownEnemySubRange, List<SonarContact> passiveContacts, List<SonarContact> activeReturns,
		List<ExplosionEvent> explosions) {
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

		// 1. Process ALL active sonar TORPEDO returns into individual 3D tracks (1-to-1 own-torpedo claim)!
		if (activeReturns != null && !activeReturns.isEmpty()) {
			lastActivePingScanTime = simTime;
			claimOwnTorpedoesActive(ownPos, activeReturns);
			boolean sawAnyEnemyTorp = false;
			int nAct = activeReturns.size();
			for (int i = 0; i < nAct; i++) {
				SonarContact c = activeReturns.get(i);
				if (!isTorpedoContact(c) || (i < claimedOwnContact.length && claimedOwnContact[i])) {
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

		// 2. Inspect passive TORPEDO contacts (1-to-1 greedy bipartite claim per OwnTorpedoFlight so a 3rd
		// enemy counter-torpedo along the same bearing is exposed on TICK 1 instead of masked!)
		SonarContact bestPassiveTorp = null;
		double bestPassiveScore = Double.NEGATIVE_INFINITY;
		if (passiveContacts != null && !passiveContacts.isEmpty()) {
			claimOwnTorpedoesPassive(ownPos, ownHeading, ownNlDb, passiveContacts);
			int nPass = passiveContacts.size();
			for (int i = 0; i < nPass; i++) {
				SonarContact c = passiveContacts.get(i);
				if (!isTorpedoContact(c) || (i < claimedOwnContact.length && claimedOwnContact[i])) {
					continue;
				}
				// Ignore spent coasting windmilling torpedoes (< 11.5 m/s passive speed estimate)
				if (c.estimatedSpeed() >= 0.0 && c.estimatedSpeed() < 11.5) {
					continue;
				}
				boolean inBaffles = Math.abs(NavMath.angleDiff(ownHeading, c.bearing())) > Math.toRadians(130.0);
				double rawRl = c.signalExcess() + ownNlDb + (inBaffles ? 20.0 : 0.0);
				boolean pingPulse = rawRl > 142.0 || c.signalExcess() > 80.0;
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
					double pingEst = Math.pow(10.0, Math.clamp((216.0 - rlWithBaf) / 10.0, 1.85, 3.45));
					kinematicEstRange = Double.isFinite(knownEnemySubRange)
							? Math.max(pingEst, Math.min(3400.0, knownEnemySubRange - 300.0)) : pingEst;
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
						// Torpedo SL at 22.6 m/s is ~133.6 dB; use realistic prior anchored by known enemy sub range
						double passPrior = Math.pow(10.0, Math.clamp((130.0 - refRl) / 10.0, 2.0, 3.50));
						if (Double.isFinite(knownEnemySubRange) && knownEnemySubRange > 600.0) {
							kinematicEstRange = Math.clamp(Math.max(passPrior, knownEnemySubRange - 220.0), 350.0,
									3600.0);
						} else {
							kinematicEstRange = passPrior;
						}
					}
				} else if (!pingPulse && !inBaffles && activeTracks.isEmpty()
						&& Double.isFinite(smoothedRawRlNoBaffle) && ownNlDb < 76.0) {
					double passRange = Math.pow(10.0,
							Math.clamp((130.0 - smoothedRawRlNoBaffle) / 10.0, 1.9, 3.50));
					if (passRange < kinematicEstRange) {
						kinematicEstRange = 0.88 * kinematicEstRange + 0.12 * passRange;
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
			} else if ((simTime - lastThreatAudibleTime) > 38.0 && activeTracks.isEmpty()) {
				// Do not stay locked in blind baffle outrun forever if no active or passive torpedo has been seen for 38s
				clearListenAccumSec += dt * 0.35;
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
		// If every active track is confirmed receding and clear (>360m), drop threat immediately!
		if (!activeTracks.isEmpty() && primary != null && primary.receding && primary.dist3d(ownPos) > 360.0) {
			clearCurrentThreat();
			return ThreatAssessment.NONE;
		}

		double estRange;
		double useBearing = threatBearing;
		double useDepth = Double.NaN;
		boolean justOvershot = false;
		boolean confirmedCloseActive = false;
		boolean tailChaseAspect = false;

		if (primary != null && (simTime - primary.lastUpdateTime) < 14.0) {
			double propDist = primary.dist3d(ownPos);
			// Trust measured 3D active sonar torpedo track directly (never clamp down to blind kinematicEstRange!)
			estRange = propDist;
			kinematicEstRange = propDist;
			useBearing = NavMath.bearingTo(ownPos.x(), ownPos.y(), primary.x, primary.y);
			useDepth = primary.z;
			justOvershot = primary.receding;
			tailChaseAspect = Math.abs(NavMath.angleDiff(ownHeading, useBearing)) > Math.toRadians(125.0);
			// In a tail-chase, turning 98 deg sideways triples closing speed from 7.6 m/s to 23 m/s!
			// Wait until <=148m (inside torpedo's 190m turn radius), or <=105m if flight >175s (nearly out of fuel).
			double breakTriggerDist = tailChaseAspect
					? ((simTime - threatStartTime) > 175.0 ? 105.0 : 148.0) : 225.0;
			confirmedCloseActive = !justOvershot && (simTime - primary.lastUpdateTime) < 7.5
					&& propDist <= breakTriggerDist;
		} else {
			estRange = kinematicEstRange;
			tailChaseAspect = Math.abs(NavMath.angleDiff(ownHeading, useBearing)) > Math.toRadians(125.0);
		}

		boolean recentlyPinging = sawPingThisTick || (simTime - lastThreatPingTime) < 3.0;
		// NEVER trigger 98-deg perpendicular EVADE_BREAK from blind kinematicEstRange alone (which threw away
		// 15 m/s dead-away fuel-exhaustion outruns 30s early!). Require either a confirmed close 3D active
		// torpedo track OR very loud >=112.5 dB passive torpedo roar (~170m true range).
		double passiveBreakDb = (tailChaseAspect && (simTime - threatStartTime) > 175.0) ? 115.5 : 112.5;
		boolean confirmedClosePassive = activeTracks.isEmpty() && heardThisTick && !sawPingThisTick
				&& Double.isFinite(smoothedRawRlNoBaffle) && smoothedRawRlNoBaffle >= passiveBreakDb;
		boolean urgentTerminal = !justOvershot && (confirmedCloseActive || confirmedClosePassive);
		boolean matadorSnap = urgentTerminal && estRange <= 155.0;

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
		// Only accept genuine TORPEDO classifications (powered torpedoes have bladeRate ~1000 Hz >> 65 Hz
		// and echo length 5m < 20m, whereas UNKNOWN contacts at 5..8 dB SE have 50% speed noise and
		// frequently misclassify fast 12-15 m/s enemy submarines as >16.8 m/s phantom torpedoes!).
		return c.classification() == SonarContact.Classification.TORPEDO;
	}

	private void claimOwnTorpedoesActive(Vec3 ownPos, List<SonarContact> activeReturns) {
		int limit = Math.min(activeReturns.size(), claimedOwnContact.length);
		for (int i = 0; i < limit; i++) {
			claimedOwnContact[i] = false;
		}
		for (OwnTorpedoFlight f : ownFlights) {
			double age = simTime - f.launchTime;
			if (age < 0.0 || age > OWN_TORP_MAX_LIFE_SEC) {
				continue;
			}
			double predDist = Math.hypot(f.predX - ownPos.x(), f.predY - ownPos.y());
			double predBrg = NavMath.bearingTo(ownPos.x(), ownPos.y(), f.predX, f.predY);
			double searchRad = f.searchRadiusAt(simTime);

			int bestIdx = -1;
			double bestErr = Double.POSITIVE_INFINITY;
			for (int i = 0; i < limit; i++) {
				if (claimedOwnContact[i]) {
					continue;
				}
				SonarContact c = activeReturns.get(i);
				if (!isTorpedoContact(c)) {
					continue;
				}
				double measuredRange = c.range();
				if (predDist < 25.0 && measuredRange < 80.0) {
					bestIdx = i;
					break;
				}
				double brgErr = Math.abs(NavMath.angleDiff(predBrg, c.bearing()));
				boolean plausible = false;
				double distErr = Math.abs(measuredRange - predDist);
				if (age < 18.0) {
					double allowedAngle = age < 8.0 ? Math.toRadians(45.0) : Math.toRadians(22.0);
					plausible = brgErr <= allowedAngle && distErr <= Math.max(125.0, predDist * 0.20);
				} else if (measuredRange > 750.0 && age <= f.flightToTargetSec + 8.0) {
					double rx = ownPos.x() + measuredRange * Math.sin(c.bearing());
					double ry = ownPos.y() + measuredRange * Math.cos(c.bearing());
					distErr = Math.hypot(rx - f.predX, ry - f.predY);
					plausible = distErr <= searchRad + 160.0;
				}
				if (plausible) {
					double err = distErr + Math.toDegrees(brgErr) * 6.0;
					if (err < bestErr) {
						bestErr = err;
						bestIdx = i;
					}
				}
			}
			if (bestIdx >= 0) {
				claimedOwnContact[bestIdx] = true;
			}
		}
	}

	private void claimOwnTorpedoesPassive(
		Vec3 ownPos, double ownHeading, double ownNlDb, List<SonarContact> passiveContacts) {
		int limit = Math.min(passiveContacts.size(), claimedOwnContact.length);
		for (int i = 0; i < limit; i++) {
			claimedOwnContact[i] = false;
		}
		for (OwnTorpedoFlight f : ownFlights) {
			double age = simTime - f.launchTime;
			if (age < 0.0 || age > OWN_TORP_MAX_LIFE_SEC) {
				continue;
			}
			double predDist = Math.max(30.0, Math.hypot(f.predX - ownPos.x(), f.predY - ownPos.y()));
			double searchRad = f.searchRadiusAt(simTime);
			double predBrg = NavMath.bearingTo(ownPos.x(), ownPos.y(), f.predX, f.predY);
			double allowedAngle = age < 8.0 ? Math.toRadians(48.0)
					: Math.min(Math.toRadians(54.0), Math.atan2(searchRad + 170.0, predDist) + Math.toRadians(12.0));
			double minPossibleOwnDist = Math.max(45.0, predDist - searchRad - 180.0);
			double minFreeSpaceTl = 20.0 * Math.log10(minPossibleOwnDist) + 0.001 * minPossibleOwnDist;
			double nomFreeSpaceTl = 20.0 * Math.log10(predDist) + 0.001 * predDist;

			int bestIdx = -1;
			double bestCost = Double.POSITIVE_INFINITY;
			for (int i = 0; i < limit; i++) {
				if (claimedOwnContact[i]) {
					continue;
				}
				SonarContact c = passiveContacts.get(i);
				if (!isTorpedoContact(c) || (c.estimatedSpeed() >= 0.0 && c.estimatedSpeed() < 11.5)) {
					continue;
				}
				boolean inBaffles = Math.abs(NavMath.angleDiff(ownHeading, c.bearing())) > Math.toRadians(130.0);
				double rlWithBaf = c.signalExcess() + ownNlDb + (inBaffles ? 20.0 : 0.0);
				boolean pingPulse = rlWithBaf > 142.0 || c.signalExcess() > 80.0;
				if (pingPulse && age < 4.2) {
					continue;
				}
				if (predDist < 35.0 && age < 6.0 && !pingPulse) {
					bestIdx = i;
					break;
				}
				double brgErr = Math.abs(NavMath.angleDiff(predBrg, c.bearing()));
				if (brgErr > allowedAngle) {
					continue;
				}
				boolean plausible;
				double expectedRl;
				if (pingPulse) {
					plausible = rlWithBaf <= (220.0 - minFreeSpaceTl + 6.5);
					expectedRl = 220.0 - nomFreeSpaceTl;
				} else {
					plausible = age < 15.0 || (rlWithBaf <= (134.5 - minFreeSpaceTl + 5.0) && receivedDbTrend <= 0.16);
					expectedRl = 134.0 - nomFreeSpaceTl;
				}
				if (plausible) {
					double cost = Math.abs(rlWithBaf - expectedRl) + Math.toDegrees(brgErr) * 0.45;
					if (cost < bestCost) {
						bestCost = cost;
						bestIdx = i;
					}
				}
			}
			if (bestIdx >= 0) {
				claimedOwnContact[bestIdx] = true;
			}
		}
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
