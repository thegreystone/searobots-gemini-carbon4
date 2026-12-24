package se.hirt.searobots.sub.geminicarbon;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.MatchResult;
import se.hirt.searobots.api.PathPlanner;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.Purpose;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.ThermalLayer;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Waypoint;

import java.util.ArrayList;
import java.util.List;

/**
 * <b>Gemini Carbon</b> — Clean-room autonomous attack submarine controller for the SeaRobots
 * League.
 */
public class GeminiCarbonSubmarine implements SubmarineController {

	private static final double MIN_SURFACE_Z = -53.0;
	private static final double EMERGENCY_SHOAL_SURFACE_Z = -20.0;
	private static final double SAFE_FLOOR_MARGIN = 74.0;
	private static final double BOUNDARY_SOFT_MARGIN = 1150.0;
	private static final double WAYPOINT_ARRIVAL_DIST = 260.0;
	private static final long REPLAN_MIN_INTERVAL_TICKS = 160;
	private static final double SALVO_SECOND_SHOT_DELAY_SEC = 6.2;
	private static final double SNAP_SECOND_SHOT_DELAY_SEC = 5.4;

	private MatchConfig config;
	private TerrainMap terrain;
	private BattleArea battleArea;
	private List<ThermalLayer> thermalLayers = List.of();
	private PathPlanner pathPlanner;

	private TargetTracker tracker;
	private ThreatTracker threatTracker;

	private final List<StrategicWaypoint> objectives = new ArrayList<>();
	private int objectiveIndex;

	private List<Vec3> currentRoute = List.of();
	private int routeIndex;
	private double routeGoalX = Double.NaN;
	private double routeGoalY = Double.NaN;
	private long lastRoutePlanTick = -REPLAN_MIN_INTERVAL_TICKS;
	private long lastWaypointAdvanceTick = 0;
	private double bestWaypointDist = Double.POSITIVE_INFINITY;
	private int patrolSectorIndex;
	private int patrolAdvanceCount;

	private double simTime;
	private int prevHp;
	private boolean prevClutch = true;
	private double prevCommandedThrottle = 0.5;

	private long lastPingTick = -1000;
	private double lastPingSimTime = -100.0;
	private double postPingTurnUntil = -1.0;
	private double postPingHeading = 0.0;

	// Weapon & salvo state
	private long lastLaunchTick = -2000;
	private double lastLaunchSimTime = -100.0;
	private double tubeHoldHeading = 0.0;
	private double tubeHoldPitch = 0.0;
	private int salvoStage;
	private double salvoFirstShotTime = -100.0;
	private double nextSalvoReadyTime = 0.0;
	private int totalShotsFired;

	// Evasion & turn-commitment state
	private double evadeSideSign = 0.0;
	private double lastEvadeThreatBearing = Double.NaN;
	private double anchorThreatBrg = Double.NaN;
	private double evadeCruiseDepth = Double.NaN;
	private int terminalJinkVerticalDir;
	private double terminalCycleStartTime = -1.0;
	private int lastCycleIndex = -1;
	private double committedTurnSign = 0.0;

	@Override
	public String name() {
		return "Gemini Carbon 4";
	}

	@Override
	public String shortName() {
		return "C4";
	}

	@Override
	public TorpedoController createTorpedoController() {
		return new GeminiCarbonTorpedo();
	}

	@Override
	public void onMatchStart(MatchContext context) {
		this.config = context.config();
		this.terrain = context.terrain();
		this.battleArea = config.battleArea();
		this.thermalLayers = context.thermalLayers() != null ? context.thermalLayers() : List.of();

		this.pathPlanner = new PathPlanner(terrain, -90.0, 240.0, 100.0);
		this.tracker = new TargetTracker(terrain, battleArea, config.maxSubSpeed());
		this.threatTracker = new ThreatTracker();

		this.currentRoute = List.of();
		this.routeIndex = 0;
		this.routeGoalX = Double.NaN;
		this.routeGoalY = Double.NaN;
		this.lastRoutePlanTick = -REPLAN_MIN_INTERVAL_TICKS;
		this.lastWaypointAdvanceTick = 0;
		this.bestWaypointDist = Double.POSITIVE_INFINITY;
		this.patrolSectorIndex = (int) (Math.abs(config.worldSeed()) % 8L);
		this.patrolAdvanceCount = 0;
		this.objectiveIndex = 0;

		this.simTime = 0.0;
		this.prevHp = config.startingHp();
		this.prevClutch = true;
		this.prevCommandedThrottle = 0.5;
		this.lastPingTick = -1000;
		this.lastPingSimTime = -100.0;
		this.postPingTurnUntil = -1.0;

		this.lastLaunchTick = -2000;
		this.lastLaunchSimTime = -100.0;
		this.salvoStage = 0;
		this.salvoFirstShotTime = -100.0;
		this.nextSalvoReadyTime = 0.0;
		this.totalShotsFired = 0;

		this.evadeSideSign = 0.0;
		this.lastEvadeThreatBearing = Double.NaN;
		this.anchorThreatBrg = Double.NaN;
		this.evadeCruiseDepth = Double.NaN;
		this.terminalJinkVerticalDir = 0;
		this.terminalCycleStartTime = -1.0;
		this.lastCycleIndex = -1;
		this.committedTurnSign = 0.0;
	}

	@Override
	public void setObjectives(List<StrategicWaypoint> mandatoryObjectives) {
		objectives.clear();
		if (mandatoryObjectives != null) {
			objectives.addAll(mandatoryObjectives);
		}
		objectiveIndex = 0;
		currentRoute = List.of();
		routeGoalX = Double.NaN;
	}

	@Override
	public void onMatchEnd(MatchResult result) {
	}

	@Override
	public void onTick(SubmarineInput input, SubmarineOutput output) {
		double dt = input.deltaTimeSeconds();
		simTime += dt;
		long tick = input.tick();

		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		double speed = input.self().surgeSpeed();
		int hp = input.self().hp();
		int hpDrop = Math.max(0, prevHp - hp);
		prevHp = hp;

		// 1. Update incoming torpedo threat & enemy submarine EKF
		double ownSl = 90.0 + 2.0 * Math.abs(speed);
		if (!prevClutch && Math.abs(prevCommandedThrottle) < 0.02) {
			ownSl -= 15.0;
		}
		if (pos.z() > -50.0) {
			ownSl += 5.0 * Math.min(1.0, (pos.z() + 50.0) / 50.0);
		}
		double cavSpd = NavMath.cavitationSpeedAtDepth(pos.z());
		if (Math.abs(speed) > cavSpd) {
			ownSl += 15.0 * Math.min(1.0, (Math.abs(speed) - cavSpd) / cavSpd);
		}
		double ownNlDb = Math.max(55.0, ownSl - 35.0);

		double knownSubDist = (tracker.hasPositionFix() && tracker.secondsSinceContact() < 35.0)
				? NavMath.horizDist(pos.x(), pos.y(), tracker.x(), tracker.y()) : Double.NaN;
		ThreatTracker.ThreatAssessment threat = threatTracker.step(dt, pos, pose.heading(), speed, prevClutch,
				prevCommandedThrottle, knownSubDist, input.sonarContacts(), input.activeSonarReturns(),
				input.explosionEvents());
		int prevEnemyHits = tracker.confirmedHitsOnEnemy();
		tracker.step(dt, pos, pose.heading(), ownNlDb, hpDrop, input.sonarContacts(), input.activeSonarReturns(),
				input.explosionEvents());
		if (tracker.confirmedHitsOnEnemy() > prevEnemyHits) {
			// Enemy was just hit and crippled (~8.3 m/s max speed, +9.5 dB noise): ready immediate finisher!
			nextSalvoReadyTime = Math.min(nextSalvoReadyTime, simTime + 4.0);
		}

		if (tracker.hasPositionFix()) {
			output.publishContactEstimate(tracker.toContactEstimate());
		}

		// Instant counter-ping whenever enemy pings us so they NEVER hold a one-sided range lock!
		if (tracker.enemyRecentlyPinged(1.5) && (!tracker.hasPositionFix() || tracker.secondsSinceHardFix() > 5.2)) {
			triggerPing(tick, input, output);
		}

		if (salvoStage == 1 && (simTime - salvoFirstShotTime) > 18.0) {
			salvoStage = 0;
			nextSalvoReadyTime = simTime + 12.0;
		}

		// 2. High-level tactical controller
		double desiredHeading;
		double desiredDepth;
		double targetSpeed;
		boolean engageClutch = true;
		double desiredBallast = 0.5;

		boolean inTubeReleaseWindow = (tick - lastLaunchTick) < 48;

		if (inTubeReleaseWindow && !threat.urgentTerminal()) {
			output.setStatus("LAUNCH_HOLD");
			desiredHeading = tubeHoldHeading;
			desiredDepth = pos.z() + Math.sin(tubeHoldPitch) * 70.0;
			targetSpeed = Math.max(5.5, Math.min(9.8, NavMath.cavitationSpeedAtDepth(pos.z()) - 0.4));
		} else if (threat.active()) {
			// Sparse, surgical range-verification pings ONLY at initial threat detection, pre-terminal
			// 1150m/560m gates, and 24s blind-baffle expiry checks (never 5s continuous beacons!)
			if (threatTracker.needsRangeCheckPing(pos)) {
				triggerPing(tick, input, output);
			}

			boolean hasReliableFix = tracker.secondsSinceHardFix() <= 20.0 || tracker.confidence() >= 0.74;
			boolean holdForSalvo2 = salvoStage == 1
					&& (simTime - salvoFirstShotTime) < (SNAP_SECOND_SHOT_DELAY_SEC + 1.8)
					&& threat.estimatedRange() > 2550.0;
			// Only snap-counter when we are ALREADY near-aligned (zero multi-second turn delay into incoming torpedoes!):
			// - Long range (>2600m): can fire 2-shot salvo in 3.5s and still easily outrun
			// - Close ambush (<1850m, >950m): cannot purely outrun on fuel, so snap 1 instant torpedo if aligned (<32 deg)
			// - Mid range (1850..2600m): only fire 1 instant zero-wait torpedo if bow is already within 20 deg, else EVADE IMMEDIATELY!
			boolean longSnap = threat.estimatedRange() > 2600.0;
			boolean closeAmbushSnap = threat.estimatedRange() > 950.0 && threat.estimatedRange() <= 1850.0;
			boolean midInstantSnap = threat.estimatedRange() > 1850.0 && threat.estimatedRange() <= 2600.0;
			boolean canSnapCounter = salvoStage == 0 && (longSnap || closeAmbushSnap || midInstantSnap)
					&& input.self().torpedoesRemaining() >= 1 && threatTracker.activeOwnTorpedoCount() < 2
					&& simTime >= nextSalvoReadyTime;

			if (!threat.urgentTerminal() && tracker.hasPositionFix() && (holdForSalvo2 || hasReliableFix)
					&& input.self().torpedoesRemaining() > 0 && (holdForSalvo2 || canSnapCounter)
					&& (holdForSalvo2 || isInterceptFeasible(pos, input.self().torpedoesRemaining(), hp))
					&& tracker.positionSigma() < (holdForSalvo2 ? 300.0 : 225.0)) {
				double brgToEnemy = computeLeadBearing(pos);
				double allowedTurn = longSnap ? Math.toRadians(34.0)
						: (closeAmbushSnap ? Math.toRadians(32.0) : Math.toRadians(19.0));
				if (holdForSalvo2 || Math.abs(NavMath.angleDiff(pose.heading(), brgToEnemy)) < allowedTurn) {
					output.setStatus(holdForSalvo2 ? "COUNTER_SALVO2" : "COUNTER_FIRE");
					desiredHeading = brgToEnemy;
					desiredDepth = clampSafeOperatingDepth(pos.x(), pos.y(), Math.clamp(tracker.z(), -290.0, -75.0));
					targetSpeed = 9.5;
					if (!holdForSalvo2 || (simTime - salvoFirstShotTime) >= SNAP_SECOND_SHOT_DELAY_SEC) {
						tryLaunchTorpedo(input, output, pos, pose, true, threat.estimatedRange());
					}
				} else {
					EvasionCommand ev = computeEvasion(tick, pos, pose, speed, threat, output);
					output.setStatus(ev.status);
					desiredHeading = ev.heading;
					desiredDepth = ev.depth;
					targetSpeed = ev.speed;
					engageClutch = ev.clutch;
					desiredBallast = ev.ballast;
				}
			} else {
				EvasionCommand ev = computeEvasion(tick, pos, pose, speed, threat, output);
				output.setStatus(ev.status);
				desiredHeading = ev.heading;
				desiredDepth = ev.depth;
				targetSpeed = ev.speed;
				engageClutch = ev.clutch;
				desiredBallast = ev.ballast;
			}
		} else {
			evadeSideSign = 0.0;
			anchorThreatBrg = Double.NaN;
			evadeCruiseDepth = Double.NaN;
			terminalJinkVerticalDir = 0;
			terminalCycleStartTime = -1.0;
			lastCycleIndex = -1;

			if (objectiveIndex < objectives.size() && !tracker.hasPositionFix()) {
				output.setStatus("NAV_OBJECTIVE");
				Vec3 wp = followPlannedRoute(tick, pos, chooseObjectiveOrPatrolGoal(pos), output, Purpose.PATROL);
				desiredHeading = NavMath.bearingTo(pos.x(), pos.y(), wp.x(), wp.y());
				desiredDepth = wp.z();
				targetSpeed = Math.min(10.8, NavMath.cavitationSpeedAtDepth(pos.z()) - 0.4);
			} else if (tracker.hasPositionFix()) {
				CombatPlan cp = computeRangedCombat(tick, input, output, pos, pose, speed);
				desiredHeading = cp.heading;
				desiredDepth = cp.depth;
				targetSpeed = cp.speed;
				engageClutch = cp.clutch;
			} else if (tracker.hasBearing()) {
				output.setStatus("TMA_STALK");
				double brg = tracker.latestBearing();
				double tackSign = ((int) (simTime / 28.0) % 2 == 0) ? 1.0 : -1.0;
				desiredHeading = NavMath.normalizeAngle(brg + tackSign * Math.toRadians(36.0));
				desiredDepth = selectStealthDepth(pos.x(), pos.y(), true);

				PulseGlide pg = computePulseGlide(pos.z(), speed, 9.0, 12.0);
				targetSpeed = pg.targetSpeed;
				engageClutch = pg.engageClutch;

				if ((simTime - lastPingSimTime) > 14.0) {
					triggerPing(tick, input, output);
				}
			} else {
				if (simTime < postPingTurnUntil) {
					output.setStatus("RECON_GLIDE");
					desiredHeading = postPingHeading;
					desiredDepth = selectStealthDepth(pos.x(), pos.y(), true);
					targetSpeed = 0.0;
					engageClutch = false;
				} else {
					output.setStatus("SHADOW_SEARCH");
					Vec3 goal = chooseObjectiveOrPatrolGoal(pos);
					Vec3 wp = followPlannedRoute(tick, pos, goal, output, Purpose.PATROL);
					double baseBrg = NavMath.bearingTo(pos.x(), pos.y(), wp.x(), wp.y());
					double weave = Math.toRadians(20.0) * Math.sin(simTime * 0.16);
					desiredHeading = NavMath.normalizeAngle(baseBrg + weave);
					desiredDepth = selectSearchDepth(pos.x(), pos.y());

					PulseGlide pg = computePulseGlide(pos.z(), speed, 11.5, 8.0);
					targetSpeed = pg.targetSpeed;
					engageClutch = pg.engageClutch;

					double reconInterval = simTime < 60.0 ? 30.0 : 26.0;
					if (simTime > 11.0 && (simTime - lastPingSimTime) >= reconInterval) {
						if (triggerPing(tick, input, output)) {
							postPingTurnUntil = simTime + 4.8;
							postPingHeading = NavMath.normalizeAngle(baseBrg + (((tick & 1L) == 0L) ? 0.65 : -0.65));
						}
					}
				}
			}
		}

		// 3. Kinematic 3D Safety Shield (checks BOTH actual pose.heading() AND desiredHeading!)
		SafetyAdjusted safe = applyKinematicSafetyShield(pos, pose, speed, desiredHeading, desiredDepth, targetSpeed,
				engageClutch, desiredBallast, input.recommendedTerrainClearance(), hp, inTubeReleaseWindow);

		// 4. Low-level non-stalling attitude & propulsion controllers
		applyActuators(input, output, pose, speed, safe.heading, safe.depth, safe.speed, safe.clutch, safe.ballast);
	}

	private record PulseGlide(double targetSpeed, boolean engageClutch) {
	}

	private PulseGlide computePulseGlide(double currentZ, double currentSpeed, double pulseSec, double glideSec) {
		double maxSilentSpeed = Math.min(9.5, NavMath.cavitationSpeedAtDepth(currentZ) - 0.5);
		double cycle = pulseSec + glideSec;
		double phase = simTime % cycle;
		if (currentSpeed < 4.4 || phase < pulseSec) {
			return new PulseGlide(maxSilentSpeed, true);
		}
		return new PulseGlide(0.0, false);
	}

	private record CombatPlan(double heading, double depth, double speed, boolean clutch) {
	}

	private double computeLeadBearing(Vec3 pos) {
		Vec3 rel = new Vec3(tracker.x() - pos.x(), tracker.y() - pos.y(), tracker.z() - pos.z());
		double tIntercept = NavMath.solveInterceptTime(rel.x(), rel.y(), rel.z(), tracker.vx(), tracker.vy(),
				tracker.vz(), NavMath.TORPEDO_CRUISE_SPEED);
		Vec3 aimPos = tracker.predictPosition(Math.min(tIntercept, 115.0));
		return NavMath.bearingTo(pos.x(), pos.y(), aimPos.x(), aimPos.y());
	}

	private CombatPlan computeRangedCombat(
		long tick, SubmarineInput input, SubmarineOutput output, Vec3 pos, Pose pose, double speed) {
		double dist = NavMath.horizDist(pos.x(), pos.y(), tracker.x(), tracker.y());
		double sigma = tracker.positionSigma();
		int torpsLeft = input.self().torpedoesRemaining();
		int ownInFlight = threatTracker.activeOwnTorpedoCount();

		Vec3 rel = new Vec3(tracker.x() - pos.x(), tracker.y() - pos.y(), tracker.z() - pos.z());
		double tIntercept = NavMath.solveInterceptTime(rel.x(), rel.y(), rel.z(), tracker.vx(), tracker.vy(),
				tracker.vz(), NavMath.TORPEDO_CRUISE_SPEED);
		Vec3 aimPos = tracker.predictPosition(Math.min(tIntercept, 115.0));
		double leadBearing = NavMath.bearingTo(pos.x(), pos.y(), aimPos.x(), aimPos.y());

		boolean corridorClear = NavMath.hasTorpedoCorridor(terrain, pos.x(), pos.y(), pos.z(), aimPos.x(), aimPos.y(),
				aimPos.z());

		// Active Fire-Control Ping Policy
		boolean wantSalvo2Fix = salvoStage == 1
				&& (simTime - salvoFirstShotTime) >= (SALVO_SECOND_SHOT_DELAY_SEC - 1.1)
				&& tracker.secondsSinceHardFix() >= 4.5;
		boolean wantSecondVelocityPing = !tracker.hasVelocityEstimate() && tracker.secondsSinceHardFix() >= 5.02
				&& dist <= 3450.0 && torpsLeft > 0 && ownInFlight < 2;
		boolean wantPreShotLock = dist <= 3450.0 && torpsLeft > 0 && ownInFlight < 2
				&& (sigma > 145.0 || tracker.secondsSinceHardFix() > 14.0);
		boolean lostContactRefresh = (tracker.secondsSinceContact() > 12.5 || tracker.secondsSinceHardFix() > 22.0)
				&& dist <= 4600.0 && (simTime - lastPingSimTime) > 13.0;

		if (wantSalvo2Fix || wantSecondVelocityPing || wantPreShotLock || lostContactRefresh) {
			triggerPing(tick, input, output);
		}

		if (sigma < 300.0 && dist < 3600.0) {
			output.publishFiringSolution(
					new FiringSolution(aimPos.x(), aimPos.y(), tracker.heading(), tracker.speed(), tracker.confidence()));
		}

		boolean enemyWounded = tracker.confirmedHitsOnEnemy() > 0;
		boolean hasReliableRangeFix = tracker.secondsSinceHardFix() <= 24.0 || tracker.confidence() >= 0.72;
		// Allow an immediate single Executioner finisher onto a wounded enemy even while 1 prior torpedo is still searching!
		int maxSimultaneousOwn = enemyWounded ? 3 : 2;
		boolean ammoAllowsSalvo = torpsLeft > 0 && (salvoStage == 1
				|| (simTime >= nextSalvoReadyTime && ownInFlight < maxSimultaneousOwn
						&& (torpsLeft > 2 || dist <= 2150.0 || enemyWounded || isEndgame(tick))));
		boolean interceptOk = isInterceptFeasible(pos, torpsLeft, input.self().hp());
		boolean solutionReadyToShoot = ammoAllowsSalvo && hasReliableRangeFix && corridorClear && dist >= 165.0
				&& interceptOk && sigma <= (salvoStage == 1 || enemyWounded ? 255.0 : 195.0)
				&& tracker.secondsSinceContact() < 15.0;

		if (solutionReadyToShoot) {
			output.setStatus(salvoStage == 1 ? "AIM_BRACKET" : "AIM_INTERCEPT");
			double combatDepth = clampSafeOperatingDepth(pos.x(), pos.y(), Math.clamp(tracker.z(), -290.0, -70.0));
			double cavSpd = NavMath.cavitationSpeedAtDepth(pos.z()) - 0.2;

			// Space Shot #2 by 4.0s (~90m downrange separation) so Shot #1's 50m blast radius in 0.1.5
			// NEVER disables or sympathetically detonates Shot #2!
			boolean timingReady = salvoStage == 0 || (simTime - salvoFirstShotTime) >= SALVO_SECOND_SHOT_DELAY_SEC;
			if (timingReady) {
				tryLaunchTorpedo(input, output, pos, pose, false, Double.POSITIVE_INFINITY);
			}
			return new CombatPlan(leadBearing, combatDepth, Math.min(10.5, cavSpd), true);
		}

		// Post-Salvo Shoot-and-Scoot while our salvo swims downrange:
		// First 52s: run continuously at max non-cavitating speed (~10.1 m/s at -265m -> 0 dB self-noise penalty!)
		// along 128 deg off enemy bearing (outside the 130 deg stern baffle -> 0 dB baffle penalty!) to open +320m
		// separation against any silent counter-salvo while maintaining full 2,800m passive torpedo hearing!
		if (ownInFlight >= 2 || (ownInFlight == 1 && salvoStage == 0 && (simTime - lastLaunchSimTime) < 35.0)) {
			output.setStatus("FLANK_SCOOT");
			double toEnemyBrg = NavMath.bearingTo(pos.x(), pos.y(), tracker.x(), tracker.y());
			double flankSign = chooseBestFlankSign(pos, pose.heading(), speed, toEnemyBrg);
			double stealthZ = selectStealthDepth(pos.x(), pos.y(), true);
			double sinceLaunch = simTime - lastLaunchSimTime;
			double relOffDeg = sinceLaunch < 52.0 ? 128.0 : 104.0;
			double flankHeading = selectBestAwayEscapeBearing(pos, pose.heading(), speed, toEnemyBrg,
					flankSign * relOffDeg);
			output.publishStrategicWaypoint(new Waypoint(pos.x() + Math.sin(flankHeading) * 1200.0,
					pos.y() + Math.cos(flankHeading) * 1200.0, stealthZ, true), Purpose.STEALTH_TRANSIT);
			if (sinceLaunch < 52.0) {
				double silentMax = Math.min(10.2, NavMath.cavitationSpeedAtDepth(pos.z()) - 0.25);
				return new CombatPlan(flankHeading, stealthZ, silentMax, true);
			}
			PulseGlide pg = computePulseGlide(pos.z(), speed, 10.0, 10.0);
			return new CombatPlan(flankHeading, stealthZ, pg.targetSpeed, pg.engageClutch);
		}

		output.setStatus(corridorClear ? "HUNT_CLOSE" : "FLANK_ISLAND");
		Vec3 interceptGoal = selectAttackPosition(pos, aimPos, corridorClear);
		Vec3 wp = followPlannedRoute(tick, pos, interceptGoal, output, Purpose.INTERCEPT);
		double routeBrg = NavMath.bearingTo(pos.x(), pos.y(), wp.x(), wp.y());

		if (corridorClear && dist > 2600.0 && sigma > 170.0) {
			double tackSign = ((int) (simTime / 24.0) % 2 == 0) ? 1.0 : -1.0;
			routeBrg = NavMath.normalizeAngle(routeBrg + tackSign * Math.toRadians(22.0));
		}

		double radialVel = dist > 1.0 ? ((rel.x() * tracker.vx() + rel.y() * tracker.vy()) / dist) : 0.0;
		// When chasing a fast fleeing sprinter (>5.5 m/s radial away), dive deep (-290m) and pursue at
		// 13.2 m/s to corner them against the arena boundary while keeping 2,800m bow torpedo hearing!
		if (radialVel > 5.5 && dist > 1800.0) {
			double deepChaseZ = clampSafeOperatingDepth(pos.x(), pos.y(), -295.0);
			return new CombatPlan(routeBrg, deepChaseZ, 13.2, true);
		}

		double huntDepth = selectStealthDepth(pos.x(), pos.y(), dist > 2800.0);
		double cavLimit = NavMath.cavitationSpeedAtDepth(pos.z()) - 0.3;
		if (!corridorClear || (dist > 3100.0 && tracker.secondsSinceHardFix() <= 16.0)) {
			return new CombatPlan(routeBrg, huntDepth, Math.min(11.2, cavLimit), true);
		}
		if (dist > 3100.0) {
			// Periodic quiet glide windows (55 dB self-noise!) at long range give +17 dB active/passive detection!
			PulseGlide pgLong = computePulseGlide(pos.z(), speed, 13.5, 6.5);
			return new CombatPlan(routeBrg, huntDepth, pgLong.targetSpeed, pgLong.engageClutch);
		}
		PulseGlide pg = computePulseGlide(pos.z(), speed, 9.0, 11.0);
		return new CombatPlan(routeBrg, huntDepth, pg.targetSpeed, pg.engageClutch);
	}

	private boolean isInterceptFeasible(Vec3 ownPos, int torpsLeft, int ownHp) {
		double dx = tracker.x() - ownPos.x();
		double dy = tracker.y() - ownPos.y();
		double dz = tracker.z() - ownPos.z();
		double dist = Math.hypot(dx, dy);
		if (dist < 1.0) {
			return true;
		}
		// Check whether the enemy is pinned near an arena wall or island behind them (limiting an EVADE SPRINT!)
		double ux = dx / dist;
		double uy = dy / dist;
		boolean enemyPinned = false;
		for (double back = 450.0; back <= 1700.0; back += 420.0) {
			double bx = tracker.x() + ux * back;
			double by = tracker.y() + uy * back;
			if ((battleArea != null && battleArea.distanceToBoundary(bx, by) < 480.0)
					|| (terrain != null && terrain.elevationAt(bx, by) > -65.0)) {
				enemyPinned = true;
				break;
			}
		}
		double radialVel = (dx * tracker.vx() + dy * tracker.vy()) / dist;
		double enemySpd = tracker.speed();
		// A wounded enemy (<50 HP after Shot #1) has its max thrust crippled to ~8.3 m/s and can NEVER outrun
		// a follow-up torpedo even out to 3,800m!
		if (tracker.confirmedHitsOnEnemy() > 0) {
			if (dist > 3800.0) {
				return false;
			}
			double tWounded = NavMath.solveInterceptTime(dx, dy, dz, tracker.vx(), tracker.vy(), tracker.vz(),
					NavMath.TORPEDO_CRUISE_SPEED);
			return tWounded <= 186.0;
		}
		// If WE are wounded (<680 HP -> crippled max speed <=10.5 m/s), do NOT allow long-range opponents to kite
		// us from 3,200..3,550m while we hold 8/8 unfired torpedoes!
		if (ownHp < 680 && torpsLeft >= 3) {
			if (dist > 3520.0) {
				return false;
			}
			double tSelfHurt = NavMath.solveInterceptTime(dx, dy, dz, tracker.vx(), tracker.vy(), tracker.vz(),
					NavMath.TORPEDO_CRUISE_SPEED);
			return tSelfHurt <= 172.0;
		}
		// Against slow/stalking opponents (<=6.8 m/s, not fleeing), engage out to 3,250m so 3,500m snipers
		// (like house gemini) cannot shoot-and-scoot uncontested; against fast (>8.5 m/s) open-water sprinters,
		// hold until 2,680m.
		double openWaterMax;
		if (torpsLeft >= 6) {
			openWaterMax = radialVel < -3.0 ? 3150.0
					: (radialVel <= 1.2 ? (enemySpd <= 6.8 ? 3260.0 : (enemySpd > 8.8 ? 2700.0 : 2960.0)) : 2420.0);
		} else {
			openWaterMax = radialVel > 3.5 ? 2280.0
					: (radialVel < -3.0 ? 2900.0 : (enemySpd <= 6.8 ? 2980.0 : (enemySpd > 8.8 ? 2560.0 : 2760.0)));
		}
		double maxDist = torpsLeft >= 4 ? (enemyPinned ? Math.max(openWaterMax, 3150.0) : openWaterMax)
				: (torpsLeft >= 2 ? (enemyPinned ? 2720.0 : 2480.0) : 2280.0);
		if (dist > maxDist) {
			return false;
		}
		double tIntercept = NavMath.solveInterceptTime(dx, dy, dz, tracker.vx(), tracker.vy(), tracker.vz(),
				NavMath.TORPEDO_CRUISE_SPEED);
		double maxT = torpsLeft >= 6 ? 156.0 : (torpsLeft >= 4 ? 142.0 : 126.0);
		return tIntercept <= maxT;
	}

	private void tryLaunchTorpedo(
		SubmarineInput input, SubmarineOutput output, Vec3 pos, Pose pose, boolean snapShot, double threatRange) {
		if (input.self().torpedoesRemaining() <= 0 || (input.tick() - lastLaunchTick) < 55) {
			return;
		}
		// Never eject a torpedo into rising terrain right in front of our bow!
		if (!NavMath.isTubeExitSafeFromTerrain(terrain, pos, pose.heading(), pose.pitch())) {
			return;
		}

		Vec3 rel = new Vec3(tracker.x() - pos.x(), tracker.y() - pos.y(), tracker.z() - pos.z());
		double tGo = NavMath.solveInterceptTime(rel.x(), rel.y(), rel.z(), tracker.vx(), tracker.vy(), tracker.vz(),
				NavMath.TORPEDO_CRUISE_SPEED);
		double horizon = Math.min(tGo, 105.0);

		double tvx = tracker.vx();
		double tvy = tracker.vy();
		double searchSign = (totalShotsFired % 2 == 0) ? 1.0 : -1.0;

		Vec3 navAim = tracker.predictPosition(horizon);
		double aimX = navAim.x();
		double aimY = navAim.y();
		if (salvoStage == 1 && Math.hypot(tvx, tvy) <= 2.0) {
			double toTarget = NavMath.bearingTo(pos.x(), pos.y(), tracker.x(), tracker.y());
			double perp = toTarget + searchSign * (Math.PI * 0.5);
			tvx += Math.sin(perp) * 2.2;
			tvy += Math.cos(perp) * 2.2;
			double[] b = NavMath.clampInsideBattleArea(battleArea, aimX + Math.sin(perp) * 140.0,
					aimY + Math.cos(perp) * 140.0, 90.0);
			if (terrain == null || terrain.elevationAt(b[0], b[1]) <= -45.0) {
				aimX = b[0];
				aimY = b[1];
			}
		}
		double aimZ = Math.clamp(tracker.z() + tracker.vz() * Math.min(horizon, 12.0), -390.0, -20.0);

		if (!NavMath.hasTorpedoCorridor(terrain, pos.x(), pos.y(), pos.z(), aimX, aimY, aimZ)) {
			// Fall back to direct EKF target position if extrapolated lead point clips an island behind target!
			if (NavMath.hasTorpedoCorridor(terrain, pos.x(), pos.y(), pos.z(), tracker.x(), tracker.y(), aimZ)) {
				aimX = tracker.x();
				aimY = tracker.y();
			} else {
				return;
			}
		}

		double leadBearing = NavMath.bearingTo(pos.x(), pos.y(), aimX, aimY);
		// Torpedo turn radius is ~112m at ejection speed, so off-boresight launches up to 44 deg snap
		// (or 28 deg standard) quickly curve onto leadBearing without freezing submarine fire control!
		double alignTolerance = snapShot ? Math.toRadians(44.0) : Math.toRadians(28.0);
		if (Math.abs(NavMath.angleDiff(pose.heading(), leadBearing)) > alignTolerance) {
			return;
		}

		// Asymmetric Hammer & Executioner warhead fusing (blast-deconflicted at >=140m / 6.2s in 0.1.5):
		// Shot #1 ("Hammer") uses 5.0m min fuse for ~975 HP crippling strike (+ 22.0m true-CPA salvage = 376+ HP).
		// Shot #2 ("Executioner") or wounded-target finisher uses 18.5m fuse (~480 HP direct, + 40.5m CPA
		// salvage = 43..138+ HP!) guaranteeing 100% lethality against 12..28 HP wounded survivors!
		boolean executionerWarhead = salvoStage == 1 || tracker.confirmedHitsOnEnemy() > 0;
		double rawFuse = executionerWarhead ? 18.5 : 5.0;
		double cpaSalvageLimit = executionerWarhead ? 40.5 : 22.0;
		double fuseRadius = config != null ? Math.clamp(rawFuse, config.minFuseRadius(), config.maxFuseRadius())
				: rawFuse;

		double dist = NavMath.horizDist(pos.x(), pos.y(), tracker.x(), tracker.y());
		Vec3 ownGroundVel = input.groundVelocity();
		double silentAcqRange = Math.clamp(dist * 0.72 + tracker.positionSigma() * 2.2, 1050.0, 2050.0);

		String mission = buildMissionString(tracker.x(), tracker.y(), aimZ, tvx, tvy, tracker.vz(), pos.x(), pos.y(),
				pos.z(), ownGroundVel.x(), ownGroundVel.y(), searchSign, silentAcqRange, cpaSalvageLimit);

		double launchPitch = Math.clamp(Math.atan2(aimZ - pos.z(), Math.max(140.0, dist)), -Math.toRadians(14.0),
				Math.toRadians(16.0));
		output.launchTorpedo(new TorpedoLaunchCommand(leadBearing, launchPitch, fuseRadius, mission));

		threatTracker.registerOwnLaunch(pos, pose.heading(), aimX, aimY);
		lastLaunchTick = input.tick();
		lastLaunchSimTime = simTime;
		tubeHoldHeading = leadBearing;
		tubeHoldPitch = launchPitch;
		totalShotsFired++;

		// Pair Shot #1 with Shot #2 unless enemy is already wounded, we are on our final torpedo,
		// or an incoming threat is <2600m (where waiting 3.5s for Shot #2 costs 110m+ outrun margin!).
		boolean wantSecondShot = salvoStage == 0 && tracker.confirmedHitsOnEnemy() == 0
				&& input.self().torpedoesRemaining() >= 2 && (!snapShot || threatRange > 2600.0);
		if (wantSecondShot) {
			salvoStage = 1;
			salvoFirstShotTime = simTime;
		} else {
			salvoStage = 0;
			nextSalvoReadyTime = simTime + (snapShot ? 20.0 : 24.0);
		}
	}

	private static String buildMissionString(
		double tx, double ty, double tz, double tvx, double tvy, double tvz, double ox, double oy, double oz,
		double ovx, double ovy, double searchSign, double acqRange, double cpaLimit) {
		StringBuilder sb = new StringBuilder(124);
		appendTenths(sb, tx).append(',');
		appendTenths(sb, ty).append(',');
		appendTenths(sb, tz).append(',');
		appendHundredths(sb, tvx).append(',');
		appendHundredths(sb, tvy).append(',');
		appendHundredths(sb, tvz).append(',');
		appendTenths(sb, ox).append(',');
		appendTenths(sb, oy).append(',');
		appendTenths(sb, oz).append(',');
		appendHundredths(sb, ovx).append(',');
		appendHundredths(sb, ovy).append(',');
		sb.append(Math.round(searchSign)).append(',');
		sb.append(Math.round(acqRange)).append(',');
		appendTenths(sb, cpaLimit);
		return sb.toString();
	}

	private static StringBuilder appendTenths(StringBuilder sb, double v) {
		long scaled = Math.round(v * 10.0);
		if (scaled < 0) {
			sb.append('-');
			scaled = -scaled;
		}
		sb.append(scaled / 10).append('.').append(scaled % 10);
		return sb;
	}

	private static StringBuilder appendHundredths(StringBuilder sb, double v) {
		long scaled = Math.round(v * 100.0);
		if (scaled < 0) {
			sb.append('-');
			scaled = -scaled;
		}
		sb.append(scaled / 100).append('.');
		long rem = scaled % 100;
		if (rem < 10) {
			sb.append('0');
		}
		sb.append(rem);
		return sb;
	}

	private record EvasionCommand(double heading, double depth, double speed, boolean clutch, double ballast,
			String status) {
	}

	/**
	 * Three-band active-sonar-informed 3D torpedo evasion:
	 * <ol>
	 * <li><b>Long range (&gt; 1650m):</b> {@code 158 deg} away-sprint at 15 m/s bleeds out the
	 * torpedo's 240s fuel completely.</li>
	 * <li><b>Mid range (430m..1650m):</b> {@code 126 deg} quartering-away sprint builds lateral
	 * displacement and pre-loads yaw rate in {@code evadeSideSign}.</li>
	 * <li><b>Terminal (&le; 430m):</b> Tightens the SAME turn direction to {@code 80 deg} (zero
	 * rudder-slew reversal lag!) at 10.5 m/s (tighter 139m turn radius!) while diving/climbing
	 * opposite the torpedo's measured depth to starve its shared yaw+pitch steering budget!</li>
	 * </ol>
	 */
	private EvasionCommand computeEvasion(
		long tick, Vec3 pos, Pose pose, double speed, ThreatTracker.ThreatAssessment threat, SubmarineOutput output) {
		double tBrg = threat.bearing();

		if (!Double.isFinite(evadeCruiseDepth)) {
			evadeCruiseDepth = clampSafeOperatingDepth(pos.x(), pos.y(), Math.clamp(pos.z(), -230.0, -110.0));
		}

		if (evadeSideSign == 0.0) {
			evadeSideSign = chooseBestEvasionSide(pos, pose.heading(), speed, tBrg, 172.0);
		}
		lastEvadeThreatBearing = tBrg;

		// Terminal 3D Anchored Scissors S-Break (r <= 255m):
		// Alternates +98 deg / -98 deg across the anchored approach axis every 14.5s paired with full safe
		// vertical jinks so we NEVER fly straight during the final 255m, and never loop 360 deg into Torp #2!
		if (threat.urgentTerminal() && !threat.justOvershot()) {
			if (terminalCycleStartTime < 0.0) {
				terminalCycleStartTime = simTime;
				lastCycleIndex = -1;
				if (!Double.isFinite(anchorThreatBrg)) {
					anchorThreatBrg = tBrg;
				}
			} else if (Double.isFinite(anchorThreatBrg)) {
				double drift = Math.clamp(NavMath.angleDiff(anchorThreatBrg, tBrg), -Math.toRadians(35.0),
						Math.toRadians(35.0));
				anchorThreatBrg = NavMath.normalizeAngle(anchorThreatBrg + drift * 0.05);
			}
			double refBrg = Double.isFinite(anchorThreatBrg) ? anchorThreatBrg : tBrg;

			double elapsed = simTime - terminalCycleStartTime;
			int cycleIdx = (int) (elapsed / 14.5);

			double worstAheadFloor = terrain != null ? terrain.elevationAt(pos.x(), pos.y()) : -600.0;
			if (terrain != null) {
				for (double d = 70.0; d <= 280.0; d += 70.0) {
					worstAheadFloor = Math.max(worstAheadFloor, terrain
							.elevationAt(pos.x() + Math.sin(pose.heading()) * d, pos.y() + Math.cos(pose.heading()) * d));
				}
			}
			double safeDiveFloor = Math.clamp(worstAheadFloor + 54.0, -295.0, -48.0);
			double downwardRoom = pos.z() - safeDiveFloor;
			double upwardRoom = -44.0 - pos.z();

			if (cycleIdx != lastCycleIndex) {
				if (lastCycleIndex >= 0) {
					evadeSideSign = -evadeSideSign;
					terminalJinkVerticalDir = -terminalJinkVerticalDir;
					if ((terminalJinkVerticalDir < 0 && downwardRoom < 36.0)
							|| (terminalJinkVerticalDir > 0 && upwardRoom < 36.0)) {
						terminalJinkVerticalDir = upwardRoom >= downwardRoom ? 1 : -1;
					}
				} else {
					// On initial terminal break, jink vertically OPPOSITE the incoming torpedo's measured 3D depth!
					if (Double.isFinite(threat.estimatedDepth())) {
						boolean torpAboveUs = threat.estimatedDepth() > pos.z();
						if (torpAboveUs && downwardRoom >= 38.0) {
							terminalJinkVerticalDir = -1;
						} else if (!torpAboveUs && upwardRoom >= 38.0) {
							terminalJinkVerticalDir = 1;
						} else {
							terminalJinkVerticalDir = upwardRoom >= downwardRoom ? 1 : -1;
						}
					} else {
						terminalJinkVerticalDir = upwardRoom >= downwardRoom ? 1 : -1;
					}
				}
				lastCycleIndex = cycleIdx;
			}

			double breakHeading = NavMath.normalizeAngle(refBrg + evadeSideSign * Math.toRadians(98.0));
			TurnArcSummary brkArc = traceTurnArc(pos, pose.heading(), speed, breakHeading, 750.0);
			if (brkArc.worstFloor > -82.0 || brkArc.minBoundaryDist < 460.0) {
				double alt = NavMath.normalizeAngle(refBrg - evadeSideSign * Math.toRadians(98.0));
				TurnArcSummary altArc = traceTurnArc(pos, pose.heading(), speed, alt, 750.0);
				if (altArc.worstFloor <= -82.0 && altArc.minBoundaryDist >= 460.0) {
					evadeSideSign = -evadeSideSign;
					breakHeading = alt;
				} else {
					breakHeading = selectBestAwayEscapeBearing(pos, pose.heading(), speed, refBrg,
							evadeSideSign * 116.0);
				}
			}
			double jinkDepth = terminalJinkVerticalDir > 0 ? -46.0 : safeDiveFloor;
			double ballast = terminalJinkVerticalDir > 0 ? (pos.z() < -90.0 ? 0.68 : 0.50)
					: (pos.z() > -210.0 ? 0.32 : 0.50);
			return new EvasionCommand(breakHeading, jinkDepth, NavMath.SUB_MAX_SPEED, true, ballast, "EVADE_BREAK");
		}

		terminalCycleStartTime = -1.0;
		lastCycleIndex = -1;
		terminalJinkVerticalDir = 0;
		anchorThreatBrg = tBrg;

		double levelZ = clampSafeOperatingDepth(pos.x(), pos.y(), evadeCruiseDepth);
		double safeAwayBrg = selectBestAwayEscapeBearing(pos, pose.heading(), speed, tBrg, evadeSideSign * 172.0);
		// Only hold 8.5 m/s in the narrow <38 deg bow-on cone (~7s) so we don't charge 350m forward into
		// the threat during U-turn initiation, then slam 15.0 m/s full flank immediately past 38 deg!
		boolean deadBowOn = Math.abs(NavMath.angleDiff(pose.heading(), tBrg)) < Math.toRadians(38.0);
		double sprintSpeed = deadBowOn ? 8.5 : NavMath.SUB_MAX_SPEED;
		output.publishStrategicWaypoint(new Waypoint(pos.x() + Math.sin(safeAwayBrg) * 1400.0,
				pos.y() + Math.cos(safeAwayBrg) * 1400.0, levelZ, true), Purpose.EVADE);
		return new EvasionCommand(safeAwayBrg, levelZ, sprintSpeed, true, 0.5, "EVADE_SPRINT");
	}

	private record TurnArcSummary(double worstFloor, double nearFloor, double worstClimbSlope, double minBoundaryDist) {
	}

	/**
	 * Integrates the submarine's true curved turn trajectory from {@code actualHeading} onto
	 * {@code candHeading} (accounting for {@link NavMath#subTurnRadius} and initial angular-rate
	 * buildup) followed by straight run-out up to {@code lookahead}. Prevents 15 m/s turns from
	 * sweeping through islands or boundaries that lie between {@code actualHeading} and
	 * {@code candHeading}!
	 */
	private TurnArcSummary traceTurnArc(
		Vec3 pos, double actualHeading, double speed, double candHeading, double lookahead) {
		double worstFloor = terrain != null ? terrain.elevationAt(pos.x(), pos.y()) : -600.0;
		double nearFloor = worstFloor;
		double worstSlope = 0.0;
		double minBoundary = battleArea != null ? battleArea.distanceToBoundary(pos.x(), pos.y())
				: Double.POSITIVE_INFINITY;

		double sx = pos.x();
		double sy = pos.y();
		double curH = actualHeading;
		double remTurn = NavMath.angleDiff(actualHeading, candHeading);
		double rSteady = NavMath.subTurnRadius(Math.max(6.5, Math.abs(speed)));

		double s = 0.0;
		int stepIdx = 0;
		while (s < lookahead) {
			stepIdx++;
			// Fine 30m steps over the first 180m so our 37.5m bow + turn sideslip never skips a steep island beach!
			double ds = s < 180.0 ? 30.0 : (s < 585.0 ? 65.0 : 120.0);
			double turnGain = (stepIdx <= 2) ? 0.55 : 0.92;
			double maxStepTurn = (ds / rSteady) * turnGain;
			double stepTurn = Math.clamp(remTurn, -maxStepTurn, maxStepTurn);
			curH = NavMath.normalizeAngle(curH + stepTurn * 0.5);
			sx += Math.sin(curH) * ds;
			sy += Math.cos(curH) * ds;
			curH = NavMath.normalizeAngle(curH + stepTurn * 0.5);
			remTurn -= stepTurn;
			s += ds;

			if (terrain != null) {
				double f = terrain.elevationAt(sx, sy);
				if (s <= 210.0) {
					// Account for 12m beam + turn-skid sideslip envelope around the 75m hull
					double perpX = Math.cos(curH) * 18.0;
					double perpY = -Math.sin(curH) * 18.0;
					f = Math.max(f, Math.max(terrain.elevationAt(sx + perpX, sy + perpY),
							terrain.elevationAt(sx - perpX, sy - perpY)));
				}
				if (f > worstFloor) {
					worstFloor = f;
				}
				if (s <= 280.0 && f > nearFloor) {
					nearFloor = f;
				}
				double reqSlope = ((f + 54.0) - pos.z()) / s;
				if (reqSlope > worstSlope) {
					worstSlope = reqSlope;
				}
			}
			if (battleArea != null) {
				double b = battleArea.distanceToBoundary(sx, sy);
				if (b < minBoundary) {
					minBoundary = b;
				}
			}
		}
		return new TurnArcSummary(worstFloor, nearFloor, worstSlope, minBoundary);
	}

	/**
	 * Evaluates curved escape trajectories strictly in the away hemisphere ({@code >= 96 deg} from
	 * {@code tBrg}) so neither the turn semicircle nor the run-out crosses an island or boundary!
	 */
	private double selectBestAwayEscapeBearing(
		Vec3 pos, double ownHeading, double speed, double tBrg, double preferredRelDeg) {
		double[] relAnglesDeg = {preferredRelDeg, 174.0, -174.0, 158.0, -158.0, 142.0, -142.0, 126.0, -126.0, 110.0,
				-110.0, 96.0, -96.0};
		double bestBrg = NavMath.normalizeAngle(tBrg + Math.toRadians(preferredRelDeg));
		double bestScore = Double.NEGATIVE_INFINITY;

		for (double relDeg : relAnglesDeg) {
			double cand = NavMath.normalizeAngle(tBrg + Math.toRadians(relDeg));
			double awayCos = -Math.cos(Math.toRadians(relDeg));
			double prefDiff = Math.abs(NavMath.angleDiff(
					NavMath.normalizeAngle(tBrg + Math.toRadians(preferredRelDeg)), cand));
			double turnRad = Math.abs(NavMath.angleDiff(ownHeading, cand));
			TurnArcSummary arc = traceTurnArc(pos, ownHeading, speed, cand, 1020.0);

			double score = awayCos * 380.0 - prefDiff * 95.0 - turnRad * 32.0;
			if (arc.minBoundaryDist < 240.0) {
				score -= 22000.0 + (240.0 - arc.minBoundaryDist) * 60.0;
			} else if (arc.minBoundaryDist < 620.0) {
				score -= (620.0 - arc.minBoundaryDist) * 7.5;
			}
			if (arc.worstFloor > -42.0) {
				score -= 45000.0 + (arc.worstFloor + 42.0) * 150.0;
			} else if (arc.worstFloor > -76.0) {
				score -= 18500.0 + (arc.worstFloor + 76.0) * 90.0;
			} else if (arc.worstFloor > -100.0) {
				score -= 3200.0 + (arc.worstFloor + 100.0) * 35.0;
			}
			if (arc.worstClimbSlope > 0.28) {
				score -= (arc.worstClimbSlope - 0.28) * 3200.0;
			}
			double endX = pos.x() + Math.sin(cand) * 900.0;
			double endY = pos.y() + Math.cos(cand) * 900.0;
			if (threatTracker.isNearOwnTorpedoSearchZone(endX, endY, 1050.0)) {
				score -= 8500.0;
			}

			if (score > bestScore) {
				bestScore = score;
				bestBrg = cand;
			}
		}
		return bestBrg;
	}

	private double chooseBestEvasionSide(
		Vec3 pos, double ownHeading, double speed, double threatBearing, double angleDeg) {
		double portBrg = NavMath.normalizeAngle(threatBearing - Math.toRadians(angleDeg));
		double stbdBrg = NavMath.normalizeAngle(threatBearing + Math.toRadians(angleDeg));
		double portScore = scoreEscapeCorridor(pos, ownHeading, speed, portBrg, threatBearing);
		double stbdScore = scoreEscapeCorridor(pos, ownHeading, speed, stbdBrg, threatBearing);
		return stbdScore >= portScore ? 1.0 : -1.0;
	}

	private double scoreEscapeCorridor(Vec3 pos, double ownHeading, double speed, double candBrg, double threatBrg) {
		double turnCost = Math.abs(NavMath.angleDiff(ownHeading, candBrg)) * 75.0;
		TurnArcSummary arc = traceTurnArc(pos, ownHeading, speed, candBrg, 1150.0);
		double score = -turnCost;
		if (arc.minBoundaryDist < 650.0) {
			score -= (650.0 - arc.minBoundaryDist) * 6.0;
		}
		if (arc.worstFloor > -66.0) {
			score -= 6500.0 + (arc.worstFloor + 66.0) * 50.0;
		} else if (arc.worstFloor > -95.0) {
			score -= (arc.worstFloor + 95.0) * 30.0;
		} else {
			score += Math.min(180.0, -arc.worstFloor * 0.4);
		}
		if (terrain != null) {
			double x = pos.x() + Math.sin(candBrg) * 900.0;
			double y = pos.y() + Math.cos(candBrg) * 900.0;
			if (threatTracker.isNearOwnTorpedoSearchZone(x, y, 1050.0)) {
				score -= 7500.0;
			}
			double threatOriginX = pos.x() + Math.sin(threatBrg) * 1400.0;
			double threatOriginY = pos.y() + Math.cos(threatBrg) * 1400.0;
			double occl = NavMath.terrainOcclusionDb(terrain, new Vec3(x, y, -200.0),
					new Vec3(threatOriginX, threatOriginY, -160.0));
			score += Math.min(80.0, occl * 1.5);
		}
		return score;
	}

	private double chooseBestFlankSign(Vec3 pos, double ownHeading, double speed, double toEnemyBrg) {
		double port = NavMath.normalizeAngle(toEnemyBrg - Math.toRadians(128.0));
		double stbd = NavMath.normalizeAngle(toEnemyBrg + Math.toRadians(128.0));
		double sp = scoreEscapeCorridor(pos, ownHeading, speed, port, toEnemyBrg);
		double ss = scoreEscapeCorridor(pos, ownHeading, speed, stbd, toEnemyBrg);
		return ss >= sp ? 1.0 : -1.0;
	}

	private boolean isDirectionNavigable(Vec3 pos, double brg, double dist) {
		for (double d = 180.0; d <= dist; d += 180.0) {
			double x = pos.x() + Math.sin(brg) * d;
			double y = pos.y() + Math.cos(brg) * d;
			if (battleArea != null && battleArea.distanceToBoundary(x, y) < 500.0) {
				return false;
			}
			if (terrain != null && terrain.elevationAt(x, y) > -95.0) {
				return false;
			}
		}
		return true;
	}

	private double selectThermoclineDuckDepth(Vec3 pos, double threatDepth) {
		double floor = terrain != null ? terrain.elevationAt(pos.x(), pos.y()) : -500.0;
		double minZ = Math.max(floor + SAFE_FLOOR_MARGIN + 15.0,
				config != null ? config.ratedDepth() + 45.0 : -355.0);
		double maxZ = -42.0;
		if (minZ >= maxZ) {
			return maxZ;
		}
		if (!thermalLayers.isEmpty()) {
			ThermalLayer main = thermalLayers.getFirst();
			for (ThermalLayer l : thermalLayers) {
				if (l.gradient() > main.gradient()) {
					main = l;
				}
			}
			double refZ = Double.isFinite(threatDepth) ? threatDepth : pos.z();
			if (refZ > main.depth() && (main.bottom() - 35.0) >= minZ) {
				return Math.clamp(main.bottom() - 45.0, minZ, maxZ);
			} else if (refZ <= main.depth() && (main.top() + 25.0) <= maxZ) {
				return Math.clamp(main.top() + 30.0, minZ, maxZ);
			}
		}
		return Math.clamp(-255.0, minZ, maxZ);
	}

	private double selectStealthDepth(double x, double y, boolean preferBelowLayer) {
		double desired = -265.0;
		if (!thermalLayers.isEmpty()) {
			ThermalLayer deepest = thermalLayers.getLast();
			desired = preferBelowLayer ? Math.min(-230.0, deepest.bottom() - 35.0) : -185.0;
		}
		return clampSafeOperatingDepth(x, y, desired);
	}

	private double selectSearchDepth(double x, double y) {
		boolean sampleShallow = !thermalLayers.isEmpty() && ((int) (simTime / 45.0) % 5 == 3);
		if (sampleShallow) {
			ThermalLayer shallowest = thermalLayers.getFirst();
			return clampSafeOperatingDepth(x, y, Math.min(-55.0, shallowest.top() + 20.0));
		}
		return selectStealthDepth(x, y, true);
	}

	private double clampSafeOperatingDepth(double x, double y, double z) {
		double maxDepth = config != null ? config.ratedDepth() + 45.0 : -355.0;
		double floor = terrain != null ? terrain.elevationAt(x, y) : -600.0;
		return Math.clamp(Math.max(z, floor + SAFE_FLOOR_MARGIN), maxDepth, MIN_SURFACE_Z);
	}

	private Vec3 selectAttackPosition(Vec3 ownPos, Vec3 targetPos, boolean corridorClear) {
		if (corridorClear) {
			double dx = ownPos.x() - targetPos.x();
			double dy = ownPos.y() - targetPos.y();
			double d = Math.hypot(dx, dy);
			double standoff = 1750.0;
			if (d > standoff) {
				double gx = targetPos.x() + (dx / d) * standoff;
				double gy = targetPos.y() + (dy / d) * standoff;
				double[] b = NavMath.clampInsideBattleArea(battleArea, gx, gy, 550.0);
				return new Vec3(b[0], b[1], clampSafeOperatingDepth(b[0], b[1], -230.0));
			}
			return new Vec3(targetPos.x(), targetPos.y(), clampSafeOperatingDepth(targetPos.x(), targetPos.y(), -210.0));
		}

		double bestX = targetPos.x();
		double bestY = targetPos.y();
		double bestCost = Double.POSITIVE_INFINITY;
		for (int deg = 0; deg < 360; deg += 30) {
			double rad = Math.toRadians(deg);
			double cx = targetPos.x() + Math.sin(rad) * 1700.0;
			double cy = targetPos.y() + Math.cos(rad) * 1700.0;
			if (battleArea != null && battleArea.distanceToBoundary(cx, cy) < 600.0) {
				continue;
			}
			if (!pathPlanner.isSafe(cx, cy)) {
				continue;
			}
			double cz = clampSafeOperatingDepth(cx, cy, -200.0);
			if (!NavMath.hasTorpedoCorridor(terrain, cx, cy, cz, targetPos.x(), targetPos.y(), targetPos.z())) {
				continue;
			}
			double cost = NavMath.horizDist(ownPos.x(), ownPos.y(), cx, cy);
			if (cost < bestCost) {
				bestCost = cost;
				bestX = cx;
				bestY = cy;
			}
		}
		return new Vec3(bestX, bestY, clampSafeOperatingDepth(bestX, bestY, -210.0));
	}

	private Vec3 chooseObjectiveOrPatrolGoal(Vec3 pos) {
		while (objectiveIndex < objectives.size()) {
			StrategicWaypoint obj = objectives.get(objectiveIndex);
			double arrival = Math.max(WAYPOINT_ARRIVAL_DIST, obj.arrivalRadius() * 0.85);
			if (NavMath.horizDist(pos.x(), pos.y(), obj.x(), obj.y()) <= arrival) {
				objectiveIndex++;
				currentRoute = List.of();
				routeGoalX = Double.NaN;
			} else {
				return new Vec3(obj.x(), obj.y(), clampSafeOperatingDepth(obj.x(), obj.y(), obj.preferredDepth()));
			}
		}

		double extent = battleArea != null ? battleArea.extent() : 6500.0;
		int lapParity = (patrolAdvanceCount / 8) % 2;
		for (int tries = 0; tries < 8; tries++) {
			int idx = (patrolSectorIndex + tries) % 8;
			double angle = idx * (Math.PI * 0.25) + 0.20 + lapParity * 0.18;
			// Alternate inner (0.35R) and outer (0.63R) rings across laps so enemies behind outer islands are swept!
			double radius = extent * (((idx + lapParity) % 2 == 0) ? 0.62 : 0.35);
			double gx = Math.sin(angle) * radius;
			double gy = Math.cos(angle) * radius;
			if (NavMath.horizDist(pos.x(), pos.y(), gx, gy) < 750.0
					|| threatTracker.isNearOwnTorpedoSearchZone(gx, gy, 950.0)) {
				patrolSectorIndex = (idx + 1) % 8;
				patrolAdvanceCount++;
				continue;
			}
			if (pathPlanner.isSafe(gx, gy)) {
				patrolSectorIndex = idx;
				return new Vec3(gx, gy, selectStealthDepth(gx, gy, true));
			}
		}
		return new Vec3(0.0, 0.0, selectStealthDepth(0.0, 0.0, true));
	}

	private Vec3 followPlannedRoute(long tick, Vec3 pos, Vec3 goal, SubmarineOutput output, Purpose purpose) {
		while (routeIndex < currentRoute.size()) {
			Vec3 wp = currentRoute.get(routeIndex);
			double dWp = NavMath.horizDist(pos.x(), pos.y(), wp.x(), wp.y());
			if (dWp < WAYPOINT_ARRIVAL_DIST) {
				routeIndex++;
				lastWaypointAdvanceTick = tick;
				bestWaypointDist = Double.POSITIVE_INFINITY;
				if (routeIndex >= currentRoute.size() && objectiveIndex >= objectives.size()) {
					patrolSectorIndex = (patrolSectorIndex + 1) % 8;
					patrolAdvanceCount++;
				}
			} else {
				if (dWp + 35.0 < bestWaypointDist) {
					bestWaypointDist = dWp;
					lastWaypointAdvanceTick = tick;
				} else if ((tick - lastWaypointAdvanceTick) > 1900) {
					// Unstick if safety shield deflected us around a shoal and we haven't closed on wp for 38s
					routeIndex++;
					lastWaypointAdvanceTick = tick;
					bestWaypointDist = Double.POSITIVE_INFINITY;
					if (routeIndex >= currentRoute.size() && objectiveIndex >= objectives.size()) {
						patrolSectorIndex = (patrolSectorIndex + 1) % 8;
						patrolAdvanceCount++;
					}
					continue;
				}
				break;
			}
		}

		boolean goalMoved = Double.isNaN(routeGoalX)
				|| NavMath.horizDist(routeGoalX, routeGoalY, goal.x(), goal.y()) > 420.0;
		boolean needReplan = routeIndex >= currentRoute.size()
				|| (goalMoved && (tick - lastRoutePlanTick) >= REPLAN_MIN_INTERVAL_TICKS);

		if (needReplan) {
			currentRoute = pathPlanner.findPath(pos.x(), pos.y(), goal.x(), goal.y(), goal.z(), 0.20, 230.0);
			routeIndex = 0;
			routeGoalX = goal.x();
			routeGoalY = goal.y();
			lastRoutePlanTick = tick;
			lastWaypointAdvanceTick = tick;
			bestWaypointDist = Double.POSITIVE_INFINITY;
			if (currentRoute.isEmpty()) {
				currentRoute = List.of(goal);
			}
		}

		int limit = Math.min(currentRoute.size(), routeIndex + 16);
		for (int i = routeIndex; i < limit; i++) {
			Vec3 wp = currentRoute.get(i);
			output.publishWaypoint(new Waypoint(wp.x(), wp.y(), wp.z(), i == routeIndex));
		}
		Vec3 last = currentRoute.getLast();
		output.publishStrategicWaypoint(new Waypoint(last.x(), last.y(), last.z(), true), purpose);
		return currentRoute.get(Math.min(routeIndex, currentRoute.size() - 1));
	}

	private boolean triggerPing(long tick, SubmarineInput input, SubmarineOutput output) {
		if (input.activeSonarCooldownTicks() == 0 && (tick - lastPingTick) >= 250) {
			output.activeSonarPing();
			lastPingTick = tick;
			lastPingSimTime = simTime;
			return true;
		}
		return false;
	}

	private boolean isEndgame(long tick) {
		if (config == null) {
			return false;
		}
		return (config.matchDurationTicks() - tick) < (12L * 60L * config.tickRateHz());
	}

	private record SafetyAdjusted(double heading, double depth, double speed, boolean clutch, double ballast) {
	}

	/**
	 * Omnidirectional kinematic 3D safety shield: scans BOTH our actual current heading
	 * {@code pose.heading()} AND {@code desiredHeading} so turn inertia at 15 m/s can NEVER carry us
	 * into an island, shoal, rising ridge, or arena boundary!
	 */
	private SafetyAdjusted applyKinematicSafetyShield(
		Vec3 pos, Pose pose, double speed, double desiredHeading, double desiredDepth, double targetSpeed,
		boolean engageClutch, double desiredBallast, double advisedClearance, int hp, boolean inTubeRelease) {

		double heading = desiredHeading;
		double depth = desiredDepth;
		double spd = targetSpeed;
		boolean clutch = engageClutch;
		double ballast = desiredBallast;

		// 1. Soft Tangent-Inward Arena Boundary Guard (glides along wall without reversing into torpedoes)
		double bDist = battleArea != null ? battleArea.distanceToBoundary(pos.x(), pos.y()) : Double.POSITIVE_INFINITY;
		double lookBnd = Math.max(300.0, Math.abs(speed) * 34.0);
		double predActDist = battleArea != null
				? battleArea.distanceToBoundary(pos.x() + Math.sin(pose.heading()) * lookBnd,
						pos.y() + Math.cos(pose.heading()) * lookBnd)
				: Double.POSITIVE_INFINITY;
		double predDesDist = battleArea != null
				? battleArea.distanceToBoundary(pos.x() + Math.sin(heading) * lookBnd,
						pos.y() + Math.cos(heading) * lookBnd)
				: Double.POSITIVE_INFINITY;
		double toCenter = NavMath.bearingTo(pos.x(), pos.y(), 0.0, 0.0);

		if (battleArea != null) {
			if (bDist < 480.0 || predActDist < 240.0) {
				heading = toCenter;
				clutch = true;
				spd = Math.max(spd, 8.5);
			} else if (!inTubeRelease && (bDist < 880.0 || predDesDist < 420.0)) {
				double tangInA = NavMath.normalizeAngle(toCenter + Math.toRadians(64.0));
				double tangInB = NavMath.normalizeAngle(toCenter - Math.toRadians(64.0));
				double safeInward = Math.abs(NavMath.angleDiff(heading, tangInA)) <= Math
						.abs(NavMath.angleDiff(heading, tangInB)) ? tangInA : tangInB;
				if (Math.abs(NavMath.angleDiff(toCenter, heading)) > Math.toRadians(64.0)) {
					double urgency = Math.clamp(1.0 - Math.min(bDist, predDesDist + 180.0) / 880.0, 0.45, 1.0);
					heading = NavMath.normalizeAngle(heading + NavMath.angleDiff(heading, safeInward) * urgency);
				}
			}
		}

		// 2. Curved Turn-Trajectory Island / Shoal / Cliff / Boundary Avoidance!
		// Integrates the true semicircle turn path from pose.heading() to cand so 15 m/s turns NEVER sweep
		// through islands sitting between actualHeading and desiredHeading!
		double lookahead = Math.max(540.0, Math.abs(speed) * 52.0);
		TurnArcSummary actArc = traceTurnArc(pos, pose.heading(), speed, pose.heading(), 360.0);
		TurnArcSummary desArc = traceTurnArc(pos, pose.heading(), speed, heading, lookahead);

		if (!inTubeRelease && (terrain != null || battleArea != null)) {
			boolean hazardOnTurnArc = desArc.worstFloor > -90.0 || desArc.worstClimbSlope > 0.28
					|| desArc.minBoundaryDist < 440.0;
			boolean imminentOnActual = actArc.worstFloor > -72.0 || actArc.worstClimbSlope > 0.32
					|| actArc.minBoundaryDist < 250.0;

			if (hazardOnTurnArc || imminentOnActual) {
				double[] relTurnDegs = {0.0, -15.0, 15.0, -30.0, 30.0, -45.0, 45.0, -60.0, 60.0, -76.0, 76.0, -92.0,
						92.0, -108.0, 108.0, -124.0, 124.0, -140.0, 140.0, -156.0, 156.0, -172.0, 172.0};
				double bestHeading = heading;
				double bestScore = Double.NEGATIVE_INFINITY;
				for (int i = -1; i < relTurnDegs.length; i++) {
					double cand = (i < 0) ? heading
							: NavMath.normalizeAngle(pose.heading() + Math.toRadians(relTurnDegs[i]));
					TurnArcSummary arc = (i < 0) ? desArc : traceTurnArc(pos, pose.heading(), speed, cand, lookahead);
					double desDiffDeg = Math.toDegrees(Math.abs(NavMath.angleDiff(heading, cand)));
					double actDiffDeg = Math.toDegrees(Math.abs(NavMath.angleDiff(pose.heading(), cand)));

					double score = -desDiffDeg * 3.2 - actDiffDeg * 0.15;
					if (arc.minBoundaryDist < 220.0) {
						score -= 25000.0 + (220.0 - arc.minBoundaryDist) * 80.0;
					} else if (arc.minBoundaryDist < 540.0) {
						score -= (540.0 - arc.minBoundaryDist) * 8.0;
					}
					if (arc.worstFloor > -42.0) {
						score -= 48000.0 + (arc.worstFloor + 42.0) * 160.0;
					} else if (arc.worstFloor > -76.0) {
						score -= 18500.0 + (arc.worstFloor + 76.0) * 90.0;
					} else if (arc.worstFloor > -96.0) {
						score -= 2800.0 + (arc.worstFloor + 96.0) * 30.0;
					} else {
						score += Math.min(68.0, -arc.worstFloor * 0.45);
					}
					if (arc.worstClimbSlope > 0.28) {
						score -= (arc.worstClimbSlope - 0.28) * 3400.0;
					}
					if (score > bestScore) {
						bestScore = score;
						bestHeading = cand;
					}
				}
				heading = bestHeading;
				desArc = traceTurnArc(pos, pose.heading(), speed, heading, lookahead);
			}

			// Emergency speed brake ONLY for true shallow surface islands/beaches (> -44m) that cannot be
			// climbed over because of the ocean surface ceiling! Over -50m..-200m ridges, maintain FULL 15 m/s
			// outrun speed and hydrodynamic stern-plane lift while climbing to EMERGENCY_SHOAL_SURFACE_Z (-20m)!
			double bowImminentFloor = -600.0;
			if (terrain != null) {
				double sinH = Math.sin(pose.heading());
				double cosH = Math.cos(pose.heading());
				for (double d = 18.0; d <= 175.0; d += 26.0) {
					bowImminentFloor = Math.max(bowImminentFloor,
							terrain.elevationAt(pos.x() + sinH * d, pos.y() + cosH * d));
				}
			}
			double hereFloor = terrain != null ? terrain.elevationAt(pos.x(), pos.y()) : -600.0;
			double bowClearance = pos.z() - bowImminentFloor;
			if ((bowImminentFloor > -22.0 && bowClearance < 15.0) || (pos.z() > -22.0 && hereFloor > -34.0)) {
				clutch = true;
				spd = -3.0;
			} else if ((bowImminentFloor > -44.0 && bowClearance < 22.0) || actArc.nearFloor > -42.0) {
				clutch = true;
				spd = Math.min(spd, 6.0);
			}
		}

		// Absolute Arena-Forfeit Prevention (leaving BattleArea is an instant forfeit loss!)
		if (battleArea != null && (bDist < 310.0 || predActDist < 150.0)) {
			heading = toCenter;
			clutch = true;
			spd = Math.max(spd, 8.5);
		}

		// 3. Vertical Seabed & Crush-Depth Guard across BOTH actual bow path AND curved turn path!
		double minClearance = Math.max(SAFE_FLOOR_MARGIN, advisedClearance + 48.0);
		double maxSafeDepth = config != null ? config.ratedDepth() + (hp < 650 ? 95.0 : 80.0) : -320.0;

		double localFloor = terrain != null ? terrain.elevationAt(pos.x(), pos.y()) : -600.0;
		double shallowestFloor = Math.max(localFloor, Math.max(actArc.worstFloor, desArc.worstFloor));

		double safeFloorCeiling = shallowestFloor + minClearance;
		// Stay <= -53m in open water (zero surface noise penalty!), but allow climbing to -20m over shallow
		// submerged reefs (shallowestFloor > -125m) so we maintain 44m+ keel clearance over -64m shoals!
		double effectiveCeilingZ = shallowestFloor > -125.0 ? EMERGENCY_SHOAL_SURFACE_Z : MIN_SURFACE_Z;
		depth = Math.clamp(Math.max(depth, safeFloorCeiling), maxSafeDepth, effectiveCeilingZ);

		// Gentle bottom-keel ballast assist right above shallow seabed (never full 1.0 blow -> 0m broach!)
		double localClearance = pos.z() - localFloor;
		double nearClearance = pos.z() - Math.max(localFloor, actArc.nearFloor);
		if (localClearance < 36.0 || nearClearance < 30.0) {
			ballast = pos.z() < -32.0 ? 0.78 : 0.54;
			clutch = true;
			depth = Math.max(depth, effectiveCeilingZ);
			if (localClearance < 18.0 && localFloor > -44.0) {
				spd = Math.min(spd, 6.2);
			}
		} else if (pos.z() > -42.0 && shallowestFloor <= -125.0 && ballast > 0.48) {
			ballast = 0.42;
		}

		return new SafetyAdjusted(heading, depth, spd, clutch, ballast);
	}

	private void applyActuators(
		SubmarineInput input, SubmarineOutput output, Pose pose, double speed, double desiredHeading,
		double desiredDepth, double targetSpeed, boolean engageClutch, double desiredBallast) {
		double headingError = NavMath.angleDiff(pose.heading(), desiredHeading);
		// Lock turn direction across the +-180 deg stern branch cut so U-turns never reverse mid-turn!
		if (Math.abs(headingError) > Math.toRadians(120.0)) {
			if (committedTurnSign == 0.0) {
				committedTurnSign = headingError >= 0.0 ? 1.0 : -1.0;
			}
			if (headingError * committedTurnSign < 0.0 && Math.abs(headingError) > Math.toRadians(135.0)) {
				headingError = committedTurnSign * (2.0 * Math.PI - Math.abs(headingError));
			}
		} else if (Math.abs(headingError) < Math.toRadians(80.0)) {
			committedTurnSign = 0.0;
		}

		// Dual-regime yaw controller: bang-bang full rudder above 30 deg error (saves ~20s on 172-deg evasion
		// U-turns!), blending smoothly into 6.5s lead-compensated critical damping inside 30 deg!
		double yawRate = input.self().velocity().angular().z();
		double absErr = Math.abs(headingError);
		double blend = Math.clamp((absErr - Math.toRadians(18.0)) / Math.toRadians(22.0), 0.0, 1.0);
		double yawLead = 6.5 - 3.9 * blend;
		double rudderScale = Math.toRadians(22.0 - 8.0 * blend);
		double dampedHeadingErr = headingError - yawRate * yawLead;
		double rawRudder = dampedHeadingErr / rudderScale;
		double rudder = Math.clamp(rawRudder, -NavMath.SUB_MAX_FIN, NavMath.SUB_MAX_FIN);

		// Critically-damped dual-lead pitch controller matched to SubmarinePhysics pitchTau (~8.5s):
		// leads z by 9.5s*vz and pitch by 7.2s*pitchRate -> eliminates 15 m/s porpoising and surface broaching!
		double vz = input.groundVelocity().z();
		double predZ = pose.position().z() + vz * 9.5;
		double depthError = desiredDepth - predZ;
		double localFlr = terrain != null ? terrain.elevationAt(pose.position().x(), pose.position().y()) : -600.0;
		boolean urgentShoalClimb = desiredDepth > pose.position().z() + 10.0
				&& (desiredDepth >= -45.0 || (pose.position().z() - localFlr) < 52.0);
		double maxPitchAngle = (urgentShoalClimb || Math.abs(desiredDepth - pose.position().z()) > 70.0)
				? Math.toRadians(23.0) : Math.toRadians(13.0);
		double pitchDivisor = urgentShoalClimb ? 68.0 : 130.0;
		double desiredPitch = Math.clamp(depthError / pitchDivisor, -maxPitchAngle, maxPitchAngle);
		double pitchRate = input.self().velocity().angular().y();
		double predPitch = pose.pitch() + pitchRate * 7.2;
		double rawPlanes = (desiredPitch - predPitch) / Math.toRadians(12.0);
		double sternPlanes = Math.clamp(rawPlanes, -NavMath.SUB_MAX_FIN, NavMath.SUB_MAX_FIN);

		double throttle;
		if (!engageClutch) {
			throttle = 0.0;
		} else if (targetSpeed < -0.1) {
			// Full emergency astern thrust (-0.3 * maxThrust, up to -3.0 m/s reverse speed)
			throttle = -1.0;
		} else if (targetSpeed <= 0.05) {
			throttle = 0.0;
		} else if (targetSpeed >= 14.8) {
			throttle = 1.0;
		} else {
			double feedForward = (targetSpeed / NavMath.SUB_MAX_SPEED) * (targetSpeed / NavMath.SUB_MAX_SPEED);
			double speedErr = targetSpeed - speed;
			throttle = Math.clamp(feedForward + speedErr * 0.14, 0.0, 1.0);
		}

		output.setEngineClutch(engageClutch);
		output.setThrottle(throttle);
		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
		output.setBallast(desiredBallast);

		prevClutch = engageClutch;
		prevCommandedThrottle = throttle;
	}
}
