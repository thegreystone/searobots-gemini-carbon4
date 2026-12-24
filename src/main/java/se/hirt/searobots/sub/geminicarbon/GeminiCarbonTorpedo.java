package se.hirt.searobots.sub.geminicarbon;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoInput;
import se.hirt.searobots.api.TorpedoLaunchContext;
import se.hirt.searobots.api.TorpedoOutput;
import se.hirt.searobots.api.Vec3;

/**
 * Clean-room autonomous 3D torpedo guidance controller for Gemini Carbon.
 * <p>
 * Combines:
 * <ul>
 * <li>Strict downrange hemisphere &amp; kinematic exclusion preventing boomerang friendly fire</li>
 * <li>1 Hz active 3D Alpha-Beta target velocity tracking + ocean-current crab cancellation</li>
 * <li>Exact 30&deg; non-stalling fin limits ({@code +-0.6667}) &amp; anti-orbit turn-circle throttle
 * modulation</li>
 * <li>680 m horizon-angle ridge climb + horizontal seamount skirting</li>
 * <li>Tight 5.5 m one-shot-kill fuse paired with tick-accurate CPA salvage detonation on grazing
 * passes</li>
 * </ul>
 */
public final class GeminiCarbonTorpedo implements TorpedoController {

	private static final double MIN_SURFACE_Z = -8.0;
	private static final double TERMINAL_SURFACE_Z = -3.2;
	private static final double TRANSIT_FLOOR_CLEARANCE = 24.0;
	private static final double TERMINAL_FLOOR_CLEARANCE = 6.5;
	private static final double DEFAULT_ACQUIRE_RANGE = 1900.0;

	private MatchConfig config;
	private TerrainMap terrain;
	private BattleArea battleArea;

	// Estimated target state (3D Alpha-Beta tracker)
	private boolean hasMissionTarget;
	private boolean hasActiveLock;
	private double initTargetX;
	private double initTargetY;
	private double estX;
	private double estY;
	private double estZ = -180.0;
	private double estVx;
	private double estVy;
	private double estVz;
	private double lastActiveFixTime = -1e9;
	private double lastPassiveBearingTime = -1e9;
	private double passiveBearing = Double.NaN;

	// Own-submarine launch origin & motion
	private double ownStartX;
	private double ownStartY;
	private double ownStartZ;
	private double ownVx;
	private double ownVy;
	private double downrangeDirX;
	private double downrangeDirY = 1.0;

	// Search & engagement parameters
	private double searchSign = 1.0;
	private double silentAcquireRange = DEFAULT_ACQUIRE_RANGE;
	private double configuredCpaLimit = 22.0;
	private double lastInnovHoriz = 0.0;
	private double flightTime;
	private double searchElapsed;
	private double searchCenterX;
	private double searchCenterY;
	private boolean inSearchMode;

	// Closest-point-of-approach (CPA) tracking to target hull ellipsoid
	private double prevHullDist = Double.POSITIVE_INFINITY;

	@Override
	public void onLaunch(TorpedoLaunchContext context) {
		this.config = context.config();
		this.terrain = context.terrain();
		this.battleArea = config != null ? config.battleArea() : null;

		Vec3 lp = context.launchPosition();
		this.ownStartX = lp.x();
		this.ownStartY = lp.y();
		this.ownStartZ = lp.z();
		this.estZ = Math.clamp(lp.z(), -340.0, -40.0);

		parseMissionData(context.missionData(), lp, context.launchHeading());

		double dx = estX - ownStartX;
		double dy = estY - ownStartY;
		double d = Math.hypot(dx, dy);
		if (d > 1.0) {
			downrangeDirX = dx / d;
			downrangeDirY = dy / d;
		} else {
			downrangeDirX = Math.sin(context.launchHeading());
			downrangeDirY = Math.cos(context.launchHeading());
		}
		initTargetX = estX;
		initTargetY = estY;
	}

	private void parseMissionData(String data, Vec3 launchPos, double launchHeading) {
		if (data == null || data.isBlank()) {
			estX = launchPos.x() + Math.sin(launchHeading) * 2500.0;
			estY = launchPos.y() + Math.cos(launchHeading) * 2500.0;
			hasMissionTarget = true;
			return;
		}
		String[] parts = data.split(",");
		try {
			if (parts.length >= 3) {
				estX = Double.parseDouble(parts[0].trim());
				estY = Double.parseDouble(parts[1].trim());
				estZ = Double.parseDouble(parts[2].trim());
				hasMissionTarget = Double.isFinite(estX) && Double.isFinite(estY) && Double.isFinite(estZ);
			}
			if (parts.length >= 6) {
				estVx = Double.parseDouble(parts[3].trim());
				estVy = Double.parseDouble(parts[4].trim());
				estVz = Double.parseDouble(parts[5].trim());
			}
			if (parts.length >= 11) {
				ownStartX = Double.parseDouble(parts[6].trim());
				ownStartY = Double.parseDouble(parts[7].trim());
				ownStartZ = Double.parseDouble(parts[8].trim());
				ownVx = Double.parseDouble(parts[9].trim());
				ownVy = Double.parseDouble(parts[10].trim());
			}
			if (parts.length >= 13) {
				double sign = Double.parseDouble(parts[11].trim());
				searchSign = sign < 0.0 ? -1.0 : 1.0;
				double acq = Double.parseDouble(parts[12].trim());
				if (Double.isFinite(acq) && acq > 300.0) {
					silentAcquireRange = acq;
				}
			}
			if (parts.length >= 14) {
				double cpa = Double.parseDouble(parts[13].trim());
				if (Double.isFinite(cpa) && cpa >= 8.0 && cpa <= 42.0) {
					configuredCpaLimit = cpa;
				}
			}
		} catch (NumberFormatException ignored) {
			estX = launchPos.x() + Math.sin(launchHeading) * 2500.0;
			estY = launchPos.y() + Math.cos(launchHeading) * 2500.0;
			hasMissionTarget = true;
		}
	}

	@Override
	public void onTick(TorpedoInput input, TorpedoOutput output) {
		double dt = input.deltaTimeSeconds();
		flightTime += dt;

		Pose pose = input.self();
		Vec3 pos = pose.position();
		double speed = input.speed();

		// Predicted own-submarine safety bubble: cap linear ownVx/ownVy drift at 28s because our sub
		// scoots laterally after salvo release rather than continuing straight along launch vector forever!
		double ownEffTime = Math.min(flightTime, 28.0);
		double ownPredX = ownStartX + ownVx * ownEffTime;
		double ownPredY = ownStartY + ownVy * ownEffTime;
		double ownExclRadius = Math.min(1350.0, 180.0 + 9.0 * flightTime);

		// Propagate target state
		if (hasMissionTarget || hasActiveLock) {
			double timeSinceActive = flightTime - lastActiveFixTime;
			double velDecay = (!hasActiveLock && flightTime > 40.0) ? Math.exp(-0.04 * dt)
					: (timeSinceActive > 10.0 ? Math.exp(-0.03 * dt) : 1.0);
			estVx *= velDecay;
			estVy *= velDecay;
			estVz *= Math.exp(-0.10 * dt);

			estX += estVx * dt;
			estY += estVy * dt;
			double propCeilZ = hasActiveLock ? TERMINAL_SURFACE_Z : MIN_SURFACE_Z;
			estZ = Math.clamp(estZ + estVz * dt, -560.0, propCeilZ);
			double[] clamped = NavMath.clampInsideBattleArea(battleArea, estX, estY, 75.0);
			estX = clamped[0];
			estY = clamped[1];
			if (terrain != null) {
				double f = terrain.elevationAt(estX, estY);
				if (estZ < f + 8.0) {
					estZ = Math.min(MIN_SURFACE_Z, f + 12.0);
				}
			}
		}

		// 1. Process active sonar returns
		SonarContact activeTarget = selectBestActiveTarget(pos, input.activeSonarReturns(), ownPredX, ownPredY,
				ownExclRadius);
		if (activeTarget != null) {
			double slant = activeTarget.range();
			double targetZ = Double.isFinite(activeTarget.estimatedDepth())
					? Math.clamp(activeTarget.estimatedDepth(), -600.0, -2.5) : estZ;
			double dz = targetZ - pos.z();
			double horiz = slant > Math.abs(dz) ? Math.sqrt(Math.max(0.0, slant * slant - dz * dz)) : slant * 0.98;
			double rx = pos.x() + horiz * Math.sin(activeTarget.bearing());
			double ry = pos.y() + horiz * Math.cos(activeTarget.bearing());

			double dtFix = flightTime - lastActiveFixTime;
			if (hasActiveLock && dtFix >= 0.4 && dtFix <= 8.0) {
				double resX = rx - estX;
				double resY = ry - estY;
				double resZ = targetZ - estZ;
				lastInnovHoriz = Math.hypot(resX, resY);
				// Range-adaptive Alpha-Beta gains: smooth out 2% range noise at 1-3km so fins stay un-deflected
				// at full 23.0 m/s cruise speed, then ramp to fast juke-tracking bandwidth inside 380m!
				double closeFrac = 1.0 - Math.clamp((slant - 280.0) / 920.0, 0.0, 1.0);
				double jukeBoost = (slant < 420.0 && lastInnovHoriz > 16.0) ? 0.12 : 0.0;
				double alpha = Math.min(0.92, 0.38 + 0.50 * closeFrac + jukeBoost * 0.5);
				double beta = Math.min(0.62, 0.075 + 0.425 * closeFrac + jukeBoost) / dtFix;
				double zAlpha = slant > 600.0 ? 0.14 : (0.38 + 0.44 * closeFrac);
				estX += alpha * resX;
				estY += alpha * resY;
				estZ = Math.clamp(estZ + zAlpha * resZ, -580.0, TERMINAL_SURFACE_Z);
				estVx = Math.clamp(estVx + beta * resX, -16.5, 16.5);
				estVy = Math.clamp(estVy + beta * resY, -16.5, 16.5);
				if (slant <= 600.0) {
					estVz = Math.clamp(estVz + (0.16 * closeFrac) / dtFix * resZ, -5.5, 5.5);
				} else {
					estVz *= 0.7;
				}
				double vMag = Math.hypot(estVx, estVy);
				if (vMag > 15.8) {
					estVx *= 15.8 / vMag;
					estVy *= 15.8 / vMag;
				}
			} else {
				estX = rx;
				estY = ry;
				estZ = targetZ;
			}
			hasActiveLock = true;
			hasMissionTarget = true;
			inSearchMode = false;
			lastActiveFixTime = flightTime;
		}

		// 2. Process passive sonar contacts (filtered strictly against own-sub hemisphere)
		SonarContact passiveTarget = selectBestPassiveTarget(pos, input.sonarContacts(), ownPredX, ownPredY,
				ownExclRadius);
		if (passiveTarget != null) {
			passiveBearing = passiveTarget.bearing();
			lastPassiveBearingTime = flightTime;
			if ((flightTime - lastActiveFixTime) > 3.0) {
				double curDist = (hasMissionTarget || hasActiveLock)
						? Math.clamp(NavMath.horizDist(pos.x(), pos.y(), estX, estY), 350.0, 2600.0) : 1200.0;
				double px = pos.x() + Math.sin(passiveBearing) * curDist;
				double py = pos.y() + Math.cos(passiveBearing) * curDist;
				if (!isInsideOwnExclusion(px, py, ownPredX, ownPredY, ownExclRadius)) {
					double blend = inSearchMode ? 0.45 : 0.14;
					estX = estX * (1.0 - blend) + px * blend;
					estY = estY * (1.0 - blend) + py * blend;
					hasMissionTarget = true;
					if (inSearchMode && passiveTarget.signalExcess() > 11.0) {
						inSearchMode = false;
					}
				}
			}
		}

		// 3. Search mode transitions (anchored strictly downrange!)
		double distToEst = (hasMissionTarget || hasActiveLock) ? NavMath.horizDist(pos.x(), pos.y(), estX, estY) : 0.0;
		double timeSinceActive = flightTime - lastActiveFixTime;
		if (!inSearchMode && distToEst < 140.0 && timeSinceActive > 2.8) {
			inSearchMode = true;
			searchElapsed = 0.0;
			// Anchor search 250m FURTHER downrange so search circle never drifts back toward own sub!
			searchCenterX = estX + downrangeDirX * 250.0;
			searchCenterY = estY + downrangeDirY * 250.0;
		}
		if (hasActiveLock && timeSinceActive > 9.0) {
			hasActiveLock = false;
			inSearchMode = true;
			searchElapsed = 0.0;
			searchCenterX = estX;
			searchCenterY = estY;
		}

		// 4. Active sonar pinging logic: fast arming on point-blank (<580m) ambushes, 14.5s on ranged shots!
		double distFromOwnStart = NavMath.horizDist(pos.x(), pos.y(), ownStartX, ownStartY);
		double distFromOwn = NavMath.horizDist(pos.x(), pos.y(), ownPredX, ownPredY);
		double initTargetDist = Math.hypot(initTargetX - ownStartX, initTargetY - ownStartY);
		double downrangeProg = (pos.x() - ownStartX) * downrangeDirX + (pos.y() - ownStartY) * downrangeDirY;
		boolean clearOfOwn = initTargetDist < 580.0
				? (flightTime >= 4.5 && distFromOwnStart >= 100.0 && downrangeProg >= 85.0)
				: (initTargetDist < 900.0 ? (distFromOwn >= 320.0 || flightTime >= 14.5)
						: (flightTime >= 14.5 && distFromOwnStart >= 320.0 && distFromOwn >= 280.0));
		boolean shouldPing = clearOfOwn
				&& (inSearchMode || hasActiveLock || !hasMissionTarget || distToEst <= Math.max(silentAcquireRange, 3400.0));
		if (shouldPing && input.activeSonarCooldownTicks() == 0) {
			output.activeSonarPing();
		}

		// 5. CPA Salvage Detonation: paired with tight 5.5m proximity fuse!
		// Direct hits (< 5.5m) trigger engine proximity fuse for 960-1200 HP (1-shot kill!).
		// Grazing passes (5.5m..15.5m) that start opening distance trigger manual detonation at exact CPA!
		double bowCosP = Math.cos(pose.pitch());
		double bowX = pos.x() + Math.sin(pose.heading()) * bowCosP * 2.5;
		double bowY = pos.y() + Math.cos(pose.heading()) * bowCosP * 2.5;
		double bowZ = pos.z() + Math.sin(pose.pitch()) * 2.5;
		double estHdg = Math.hypot(estVx, estVy) > 0.6 ? Math.atan2(estVx, estVy) : Double.NaN;
		double curHullDist = NavMath.approxDistanceToSubHull(bowX, bowY, bowZ, estX, estY, estZ, estHdg);

		double minSafeDetDist = (initTargetDist < 580.0 && flightTime < 22.0) ? 145.0 : 310.0;
		if (hasActiveLock && timeSinceActive > 0.03 && timeSinceActive < 1.35 && distFromOwn > minSafeDetDist
				&& flightTime > 4.0) {
			double cpaLimit = input.fuelRemaining() < 6.0 ? Math.max(configuredCpaLimit, 36.0) : configuredCpaLimit;
			Vec3 gVel = input.groundVelocity();
			double relDot = (bowX - estX) * (gVel.x() - estVx) + (bowY - estY) * (gVel.y() - estVy)
					+ (bowZ - estZ) * (gVel.z() - estVz);
			if (prevHullDist <= cpaLimit && relDot > 0.0 && curHullDist > prevHullDist + 0.12) {
				output.detonate();
				return;
			}
		}
		prevHullDist = (hasActiveLock && timeSinceActive < 1.5) ? curHullDist : Double.POSITIVE_INFINITY;

		// 6. Guidance aim point
		double aimX;
		double aimY;
		double aimZ;
		String phase;

		if (flightTime > 3.0 && distFromOwn < 220.0 && !hasActiveLock && initTargetDist >= 580.0) {
			// Strict anti-fratricide: fly away from own submarine along downrange vector
			aimX = pos.x() + downrangeDirX * 1200.0;
			aimY = pos.y() + downrangeDirY * 1200.0;
			aimZ = Math.clamp(ownStartZ - 25.0, -320.0, -30.0);
			phase = "CLEAR_OWN";
		} else if (inSearchMode) {
			searchElapsed += dt;
			double radius = Math.min(1150.0, 250.0 + 12.0 * searchElapsed);
			double omega = (19.0 / Math.max(230.0, radius)) * searchSign;
			double angle = pose.heading() + Math.copySign(Math.PI * 0.42, searchSign) + omega * dt;
			if ((flightTime - lastPassiveBearingTime) < 2.2 && Double.isFinite(passiveBearing)) {
				aimX = pos.x() + Math.sin(passiveBearing) * 850.0;
				aimY = pos.y() + Math.cos(passiveBearing) * 850.0;
			} else {
				aimX = searchCenterX + Math.sin(angle) * radius;
				aimY = searchCenterY + Math.cos(angle) * radius;
			}
			// Keep search strictly out of own-sub exclusion zone!
			if (isInsideOwnExclusion(aimX, aimY, ownPredX, ownPredY, ownExclRadius + 200.0)) {
				aimX = searchCenterX + downrangeDirX * 900.0;
				aimY = searchCenterY + downrangeDirY * 900.0;
			}
			double[] bounded = NavMath.clampInsideBattleArea(battleArea, aimX, aimY, 450.0);
			aimX = bounded[0];
			aimY = bounded[1];
			aimZ = -175.0 + 75.0 * Math.sin(searchElapsed * 0.14);
			phase = "SEARCH";
		} else {
			double effWeaponSpeed = Math.max(15.0, speed > 8.0 ? speed : NavMath.TORPEDO_CRUISE_SPEED);
			double rx = estX - pos.x();
			double ry = estY - pos.y();
			double rz = estZ - pos.z();
			double range3d = Math.hypot(Math.hypot(rx, ry), rz);
			double tGo = NavMath.solveInterceptTime(rx, ry, rz, estVx, estVy, estVz, effWeaponSpeed);
			double leadHorizon = hasActiveLock ? Math.min(tGo, 110.0) : Math.min(tGo, 55.0);
			// Anti-juke lead damping: when target maneuvers sharply at close range (<360m), damp linear velocity
			// extrapolation so the torpedo cuts inside the juke turn instead of overshooting 40-60m wide!
			if (hasActiveLock && range3d < 360.0 && lastInnovHoriz > 14.0) {
				double damp = Math.clamp(1.0 - (lastInnovHoriz - 14.0) / 70.0, 0.62, 0.90);
				leadHorizon *= damp;
			}
			double ceilZ = (hasActiveLock && range3d < 300.0) ? TERMINAL_SURFACE_Z : MIN_SURFACE_Z;
			aimX = estX + estVx * leadHorizon;
			aimY = estY + estVy * leadHorizon;
			aimZ = Math.clamp(estZ + estVz * Math.min(leadHorizon, 10.0), -560.0, ceilZ);
			double[] bounded = NavMath.clampInsideBattleArea(battleArea, aimX, aimY, 70.0);
			aimX = bounded[0];
			aimY = bounded[1];
			phase = hasActiveLock ? "TERMINAL" : "TRANSIT";
		}

		// 7. Current compensation + 680m Horizon-Angle Terrain Avoidance & Seamount Skirting
		Vec3 groundVel = input.groundVelocity();
		Vec3 waterVel = input.velocity().linear();
		double curX = groundVel.x() - waterVel.x();
		double curY = groundVel.y() - waterVel.y();

		double aimHorizDist = NavMath.horizDist(pos.x(), pos.y(), aimX, aimY);
		double desiredGroundBrg = aimHorizDist > 1.0 ? NavMath.bearingTo(pos.x(), pos.y(), aimX, aimY) : pose.heading();

		boolean closeTerminal = hasActiveLock && timeSinceActive < 2.5 && aimHorizDist < 170.0;
		double clearance = closeTerminal ? TERMINAL_FLOOR_CLEARANCE : TRANSIT_FLOOR_CLEARANCE;

		desiredGroundBrg = skirtSteepOrShallowTerrain(pos, desiredGroundBrg, aimHorizDist, aimZ, clearance);
		if (battleArea != null && battleArea.distanceToBoundary(pos.x(), pos.y()) < 280.0) {
			desiredGroundBrg = NavMath.bearingTo(pos.x(), pos.y(), 0.0, 0.0);
		}

		double nomSpd = Math.max(8.0, speed);
		double desWaterVx = Math.sin(desiredGroundBrg) * nomSpd - curX;
		double desWaterVy = Math.cos(desiredGroundBrg) * nomSpd - curY;
		double desiredHeading = NavMath.normalizeAngle(Math.atan2(desWaterVx, desWaterVy));

		// Horizon-angle vertical control: compute exact pitch needed to clear ALL ridges out to 680m!
		double desiredPitch = computeHorizonSafePitch(pos, pose.heading(), desiredGroundBrg, aimHorizDist, aimZ,
				clearance, closeTerminal);

		// 8. Non-stalling PD attitude controllers + low-drag cruise + Turn-Circle Anti-Orbit Throttle Control
		double headingError = NavMath.angleDiff(pose.heading(), desiredHeading);
		double yawRate = input.velocity().angular().z();
		double rudderScale = (aimHorizDist > 600.0 && Math.abs(headingError) < Math.toRadians(10.0))
				? Math.toRadians(36.0) : Math.toRadians(22.0);
		double rawRudder = (headingError / rudderScale) - (yawRate * 0.42);
		double rudder = Math.clamp(rawRudder, -NavMath.TORP_MAX_FIN, NavMath.TORP_MAX_FIN);

		double pitchError = desiredPitch - pose.pitch();
		double pitchRate = input.velocity().angular().y();
		double planesScale = (aimHorizDist > 600.0 && Math.abs(pitchError) < Math.toRadians(8.0))
				? Math.toRadians(24.0) : Math.toRadians(13.0);
		double rawPlanes = (pitchError / planesScale) - (pitchRate * 0.34);

		boolean urgentTerrainClimb = desiredPitch > Math.toRadians(12.0)
				|| (terrain != null && (pos.z() - terrain.elevationAt(pos.x(), pos.y())) < 34.0);
		double maxPlanes = (!urgentTerrainClimb && aimHorizDist > 550.0 && Math.abs(pitchError) < Math.toRadians(9.0))
				? 0.20
				: ((!urgentTerrainClimb && Math.abs(headingError) > Math.toRadians(28.0)
						&& Math.abs(pitchError) < Math.toRadians(12.0)) ? 0.28 : NavMath.TORP_MAX_FIN);
		double sternPlanes = Math.clamp(rawPlanes, -maxPlanes, maxPlanes);

		double throttle = 1.0;
		double absHdgErr = Math.abs(headingError);
		if ((hasActiveLock || inSearchMode) && aimHorizDist < 420.0 && absHdgErr > Math.toRadians(22.0)) {
			double turnR = NavMath.torpedoTurnRadius(speed);
			double chordNeeded = 2.0 * turnR * Math.sin(Math.min(absHdgErr, Math.PI * 0.5));
			if (aimHorizDist < chordNeeded * 1.12) {
				throttle = speed > 14.5 ? 0.22 : (speed > 11.5 ? 0.48 : 0.85);
			}
		} else if (inSearchMode && speed > 19.5) {
			throttle = 0.78;
		}

		output.setThrottle(throttle);
		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
		output.publishTarget(aimX, aimY, aimZ);
		output.publishDiagnostics(estX, estY, estZ,
				Math.hypot(estVx, estVy) > 0.4 ? NavMath.normalizeAngle(Math.atan2(estVx, estVy)) : Double.NaN,
				Math.hypot(estVx, estVy), aimX, aimY, aimZ, phase);
	}

	private boolean isInsideOwnExclusion(double cx, double cy, double ownPredX, double ownPredY, double ownExclR) {
		double dOwn = Math.hypot(cx - ownPredX, cy - ownPredY);
		double initTargetDist = Math.hypot(initTargetX - ownStartX, initTargetY - ownStartY);
		if (initTargetDist < 580.0 && flightTime < 24.0) {
			double minCloseBubble = Math.max(105.0, Math.min(250.0, initTargetDist * 0.46));
			double fwdFromOwn = (cx - ownPredX) * downrangeDirX + (cy - ownPredY) * downrangeDirY;
			if (dOwn < minCloseBubble || fwdFromOwn < 55.0) {
				return true;
			}
		} else if (dOwn < 320.0) {
			// Unconditional close-in safety bubble around own predicted submarine locus (zero self-hits ever!)
			return true;
		}
		double dOwnStart = Math.hypot(cx - ownStartX, cy - ownStartY);
		double dInitTarget = Math.hypot(cx - initTargetX, cy - initTargetY);
		// During the first 40s of an aggressive close-in shot, never exclude the actual enemy near initTarget
		// as long as it is >320m outside our own submarine bubble!
		if (hasMissionTarget && flightTime < 40.0 && dInitTarget < 340.0 && dOwnStart > 280.0) {
			return false;
		}
		if (hasMissionTarget && dOwnStart < (120.0 + 14.5 * Math.min(flightTime, 55.0))
				&& dInitTarget > (330.0 + 15.0 * Math.min(flightTime, 55.0))) {
			return true;
		}
		if (dOwn >= ownExclR) {
			return false;
		}
		return dInitTarget > dOwn * 0.96;
	}

	private SonarContact selectBestActiveTarget(
		Vec3 pos, java.util.List<SonarContact> returns, double ownPredX, double ownPredY, double ownExclR) {
		if (returns == null || returns.isEmpty()) {
			return null;
		}
		SonarContact best = null;
		double bestScore = Double.NEGATIVE_INFINITY;
		for (SonarContact c : returns) {
			if (c.classification() == SonarContact.Classification.TORPEDO || c.range() <= 0.0) {
				continue;
			}
			double targetZ = Double.isFinite(c.estimatedDepth()) ? c.estimatedDepth() : pos.z();
			double dz = targetZ - pos.z();
			double horiz = c.range() > Math.abs(dz) ? Math.sqrt(Math.max(0.0, c.range() * c.range() - dz * dz))
					: c.range();
			double rx = pos.x() + horiz * Math.sin(c.bearing());
			double ry = pos.y() + horiz * Math.cos(c.bearing());

			if (isInsideOwnExclusion(rx, ry, ownPredX, ownPredY, ownExclR)) {
				continue;
			}

			double distToEst = hasMissionTarget ? Math.hypot(rx - estX, ry - estY) : 0.0;
			double score = 6000.0 - c.range() * 0.6 - distToEst * 0.85;
			if (c.classification() == SonarContact.Classification.SUBMARINE) {
				score += 500.0;
			}
			if (score > bestScore) {
				bestScore = score;
				best = c;
			}
		}
		return best;
	}

	private SonarContact selectBestPassiveTarget(
		Vec3 pos, java.util.List<SonarContact> contacts, double ownPredX, double ownPredY, double ownExclR) {
		if (contacts == null || contacts.isEmpty()) {
			return null;
		}
		double dOwn = Math.hypot(ownPredX - pos.x(), ownPredY - pos.y());
		double ownBrg = NavMath.bearingTo(pos.x(), pos.y(), ownPredX, ownPredY);
		double ownHalfCone = Math.atan2(ownExclR, Math.max(60.0, dOwn)) + Math.toRadians(12.0);

		SonarContact best = null;
		double bestScore = Double.NEGATIVE_INFINITY;
		for (SonarContact c : contacts) {
			if (c.classification() == SonarContact.Classification.TORPEDO || c.estimatedSpeed() > 17.0) {
				continue;
			}
			if (Math.abs(NavMath.angleDiff(ownBrg, c.bearing())) < ownHalfCone) {
				continue;
			}
			// Also reject passive contacts back in our launching sub's hemisphere when in search mode!
			double bx = Math.sin(c.bearing());
			double by = Math.cos(c.bearing());
			if (inSearchMode && (bx * downrangeDirX + by * downrangeDirY) < -0.25) {
				continue;
			}
			double score = c.signalExcess();
			if (hasMissionTarget) {
				double estBrg = NavMath.bearingTo(pos.x(), pos.y(), estX, estY);
				score -= Math.toDegrees(Math.abs(NavMath.angleDiff(estBrg, c.bearing()))) * 0.25;
			}
			if (score > bestScore) {
				bestScore = score;
				best = c;
			}
		}
		return best;
	}

	/**
	 * Skirts horizontally around islands, reefs, AND steep cliff faces (&gt; 23&deg; climb slope)
	 * out to 620m ahead, while allowing locked terminal approaches onto shallow-water targets (e.g.
	 * enemy subs hugging -15m..-22m shorelines) as long as water depth clears {@code aimZ}!
	 */
	private double skirtSteepOrShallowTerrain(
		Vec3 pos, double desiredBearing, double distToTarget, double aimZ, double clearance) {
		if (terrain == null || distToTarget < 85.0) {
			return desiredBearing;
		}
		boolean lockedShallowApproach = hasActiveLock && distToTarget < 620.0;
		double maxAllowedFloor = lockedShallowApproach
				? Math.min(-5.0, Math.max(pos.z(), aimZ) - TERMINAL_FLOOR_CLEARANCE) : -24.0;
		double maxAhead = Math.min(620.0, distToTarget * 0.90);
		if (!isCorridorBlockedOrTooSteep(pos, desiredBearing, maxAhead, clearance, maxAllowedFloor)) {
			return desiredBearing;
		}

		double bestBrg = desiredBearing;
		double bestScore = Double.NEGATIVE_INFINITY;
		int[] offsetsDeg = {-22, 22, -45, 45, -70, 70, -95, 95, -125, 125};
		for (int deg : offsetsDeg) {
			double cand = NavMath.normalizeAngle(desiredBearing + Math.toRadians(deg));
			double worstFloor = Double.NEGATIVE_INFINITY;
			double maxSlope = Double.NEGATIVE_INFINITY;
			for (double d = 55.0; d <= maxAhead; d += 65.0) {
				double fx = pos.x() + Math.sin(cand) * d;
				double fy = pos.y() + Math.cos(cand) * d;
				double f = terrain.elevationAt(fx, fy);
				if (f > worstFloor) {
					worstFloor = f;
				}
				double reqSlope = ((f + clearance) - pos.z()) / d;
				if (reqSlope > maxSlope) {
					maxSlope = reqSlope;
				}
			}
			double score = -Math.abs(deg) * 0.55;
			if (worstFloor > maxAllowedFloor) {
				score -= 900.0 + (worstFloor - maxAllowedFloor) * 22.0;
			}
			if (maxSlope > 0.42) {
				score -= (maxSlope - 0.42) * 800.0;
			}
			score += Math.min(90.0, -worstFloor * 0.3);
			if (score > bestScore) {
				bestScore = score;
				bestBrg = cand;
			}
		}
		return bestBrg;
	}

	private boolean isCorridorBlockedOrTooSteep(
		Vec3 pos, double brg, double maxAhead, double clearance, double maxAllowedFloor) {
		double sinB = Math.sin(brg);
		double cosB = Math.cos(brg);
		for (double d = 55.0; d <= maxAhead; d += 65.0) {
			double f = terrain.elevationAt(pos.x() + sinB * d, pos.y() + cosB * d);
			if (f > maxAllowedFloor) {
				return true;
			}
			if (((f + clearance) - pos.z()) / d > 0.44) {
				return true;
			}
		}
		return false;
	}

	/**
	 * Computes target pitch angle by taking the maximum of the aim-point pitch and the horizon
	 * elevation angle of every terrain ridge out to 680m along BOTH current heading and desired
	 * ground bearing!
	 */
	private double computeHorizonSafePitch(
		Vec3 pos, double currentHeading, double desiredBrg, double aimHorizDist, double aimZ, double clearance,
		boolean closeTerminal) {
		double ceilZ = closeTerminal ? TERMINAL_SURFACE_Z : MIN_SURFACE_Z;
		double safeAimZ = Math.min(aimZ, ceilZ);
		if (terrain != null) {
			safeAimZ = Math.max(safeAimZ, terrain.elevationAt(pos.x(), pos.y()) + clearance);
		}
		double pitchDist = closeTerminal ? Math.max(18.0, aimHorizDist)
				: Math.max(110.0, Math.min(aimHorizDist * 0.70, 620.0));
		double minPitch = Math.atan2(safeAimZ - pos.z(), pitchDist);

		if (terrain != null) {
			double maxLookahead = Math.min(680.0, Math.max(140.0, aimHorizDist));
			double[] headings = {currentHeading, desiredBrg};
			for (double h : headings) {
				double sinH = Math.sin(h);
				double cosH = Math.cos(h);
				for (double d = 35.0; d <= maxLookahead; d += 45.0) {
					double floor = terrain.elevationAt(pos.x() + sinH * d, pos.y() + cosH * d);
					double neededZ = Math.min(ceilZ + 1.5, floor + clearance);
					// Account for ~35m pitch response lag by using effective distance max(18, d - 30)
					double horizonPitch = Math.atan2(neededZ - pos.z(), Math.max(18.0, d - 30.0));
					if (horizonPitch > minPitch) {
						minPitch = horizonPitch;
					}
				}
			}
		}

		// Surface ceiling guard
		if (pos.z() > ceilZ && minPitch > 0.0) {
			minPitch = 0.0;
		}
		return Math.clamp(minPitch, -Math.toRadians(44.0), Math.toRadians(46.0));
	}
}
