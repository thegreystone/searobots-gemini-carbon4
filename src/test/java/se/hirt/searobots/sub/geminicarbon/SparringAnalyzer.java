package se.hirt.searobots.sub.geminicarbon;

import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.VehicleConfig;
import se.hirt.searobots.engine.ControllerLoader;
import se.hirt.searobots.engine.ControllerLoader.ResolvedController;
import se.hirt.searobots.engine.HullGeometry;
import se.hirt.searobots.engine.SimulationListener;
import se.hirt.searobots.engine.SimulationLoop;
import se.hirt.searobots.engine.SimulationLoop.ControllerLimits;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;
import se.hirt.searobots.engine.WorldGenerator;

import java.io.OutputStream;
import java.io.PrintStream;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.SplittableRandom;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/**
 * Clean-room parallel headless combat analyzer.
 * <p>
 * Strictly observes ONLY match results, physical events (positions, torpedo launches, proximity
 * distances, detonations, damage, pings), and submarine status text. Never reads torpedo messages
 * or guidance diagnostics ({@code targetX/Y/Z}, {@code diag*}).
 */
public final class SparringAnalyzer {

	record TorpTrack(int id, int ownerSlot, double launchRange, long launchTick, double minDistToEnemyHull,
			double minDistToOwnHull, double finalSpeed, double finalFuel, boolean detonated, int damageToEnemy,
			int damageToSelf) {
	}

	record GameStats(int gameNum, long seed, boolean swapped, int winnerSide, String reason, long ticks, int hpSub,
			int hpOpp, int firedSub, int firedOpp, int pingsSub, int pingsOpp, int envDmgSub, int envDmgOpp,
			long cpuMsSub, String forfeitSub, String lastStatusSubOnLoss, String oppStatusSample,
			List<TorpTrack> subTorps, List<TorpTrack> oppTorps) {
	}

	public static void main(String[] args) throws Exception {
		String vsSpec = "all";
		int games = 34;
		long masterSeed = 0x20261129L;
		int threads = Math.max(2, Runtime.getRuntime().availableProcessors() - 2);
		int combatMinutes = 120;
		boolean verboseLosses = false;
		int traceGame = -1;

		for (int i = 0; i < args.length; i++) {
			switch (args[i]) {
			case "--vs" -> vsSpec = args[++i];
			case "--games" -> games = Integer.parseInt(args[++i]);
			case "--seed" -> {
				String s = args[++i].trim();
				if (s.startsWith("0x") || s.startsWith("0X")) {
					s = s.substring(2);
				}
				masterSeed = Long.parseUnsignedLong(s, 16);
			}
			case "--threads" -> threads = Integer.parseInt(args[++i]);
			case "--minutes" -> combatMinutes = Integer.parseInt(args[++i]);
			case "--verbose-losses" -> verboseLosses = true;
			case "--trace-game" -> traceGame = Integer.parseInt(args[++i]);
			}
		}

		ResolvedController challenger = ControllerLoader.fromClass(GeminiCarbonSubmarine.class);
		List<ResolvedController> opponents = "all".equalsIgnoreCase(vsSpec) ? ControllerLoader.allCombatBuiltIns()
				: List.of(ControllerLoader.resolve(vsSpec));

		// Suppress engine per-torpedo stdout chatter during parallel batch runs, keeping summary clean
		PrintStream realOut = System.out;
		System.setOut(new PrintStream(OutputStream.nullOutputStream()));
		try {
			for (ResolvedController opp : opponents) {
				runSeries(realOut, challenger, opp, games, masterSeed, threads, combatMinutes, verboseLosses,
						traceGame);
			}
		} finally {
			System.setOut(realOut);
		}
	}

	private static void runSeries(
		PrintStream out, ResolvedController sub, ResolvedController opp, int games, long masterSeed, int threads,
		int combatMinutes, boolean verboseLosses, int traceGame) throws Exception {
		SplittableRandom rng = new SplittableRandom(masterSeed);
		long[] seeds = new long[games];
		for (int i = 0; i < games; i++) {
			seeds[i] = rng.nextLong();
		}
		int maxTicks = combatMinutes * 60 * 50;
		if (traceGame >= 1 && traceGame <= games) {
			playOne(traceGame, seeds[traceGame - 1], sub, opp, maxTicks, out);
			return;
		}
		long t0 = System.currentTimeMillis();

		List<GameStats> results = new ArrayList<>(games);
		try (ExecutorService pool = Executors.newFixedThreadPool(threads)) {
			List<Future<GameStats>> futures = new ArrayList<>(games);
			for (int i = 0; i < games; i++) {
				final int gNum = i + 1;
				final long seed = seeds[i];
				futures.add(pool.submit(() -> playOne(gNum, seed, sub, opp, maxTicks, null)));
			}
			for (Future<GameStats> f : futures) {
				results.add(f.get());
			}
		}
		long wallMs = System.currentTimeMillis() - t0;

		int wins = 0, losses = 0, draws = 0, timeouts = 0, mutuals = 0, forfeits = 0;
		int totalSubTorps = 0, subHits = 0, subSelfHits = 0, subTerrainOrMissDet = 0, subFuelOrBound = 0;
		int totalOppTorps = 0, oppHits = 0, oppSelfHits = 0;
		double sumSubLaunchRange = 0.0, sumOppLaunchRange = 0.0;
		int totalSubPings = 0, totalOppPings = 0;
		int totalEnvDmgSub = 0, totalEnvDmgOpp = 0;
		long maxCpuMs = 0, sumCpuMs = 0;
		long sumWinTicks = 0;

		for (GameStats g : results) {
			if (g.winnerSide > 0) {
				wins++;
				sumWinTicks += g.ticks;
			} else if (g.winnerSide < 0) {
				losses++;
			} else {
				draws++;
				if ("TIMEOUT".equals(g.reason)) {
					timeouts++;
				} else if ("MUTUAL".equals(g.reason)) {
					mutuals++;
				}
			}
			if (!g.forfeitSub.isEmpty()) {
				forfeits++;
			}
			totalSubPings += g.pingsSub;
			totalOppPings += g.pingsOpp;
			totalEnvDmgSub += g.envDmgSub;
			totalEnvDmgOpp += g.envDmgOpp;
			maxCpuMs = Math.max(maxCpuMs, g.cpuMsSub);
			sumCpuMs += g.cpuMsSub;

			for (TorpTrack t : g.subTorps) {
				totalSubTorps++;
				sumSubLaunchRange += t.launchRange;
				if (t.damageToEnemy > 0) {
					subHits++;
				} else if (t.damageToSelf > 0) {
					subSelfHits++;
				} else if (t.detonated) {
					subTerrainOrMissDet++;
				} else {
					subFuelOrBound++;
				}
			}
			for (TorpTrack t : g.oppTorps) {
				totalOppTorps++;
				sumOppLaunchRange += t.launchRange;
				if (t.damageToEnemy > 0) {
					oppHits++;
				} else if (t.damageToSelf > 0) {
					oppSelfHits++;
				}
			}
		}

		out.println("=".repeat(96));
		out.printf(Locale.ROOT,
				"MATCHUP: %s vs %-12s | Games=%d (seed=%016x) | W=%d L=%d D=%d (TO=%d, MUT=%d) | Win=%.1f%% | %.1fs%n",
				sub.displayName(), opp.displayName(), games, masterSeed, wins, losses, draws, timeouts, mutuals,
				100.0 * wins / games, wallMs / 1000.0);
		out.printf(Locale.ROOT,
				"  OUR TORPS : fired=%d, enemyHits=%d (%.1f%%), selfHits=%d, terrainDet=%d, fuel/bound=%d, avgLaunchR=%.0fm%n",
				totalSubTorps, subHits, totalSubTorps > 0 ? 100.0 * subHits / totalSubTorps : 0.0, subSelfHits,
				subTerrainOrMissDet, subFuelOrBound,
				totalSubTorps > 0 ? sumSubLaunchRange / totalSubTorps : 0.0);
		out.printf(Locale.ROOT,
				"  OPP TORPS : fired=%d, hitsOnUs=%d (%.1f%%), oppSelfHits=%d, avgLaunchR=%.0fm%n", totalOppTorps,
				oppHits, totalOppTorps > 0 ? 100.0 * oppHits / totalOppTorps : 0.0, oppSelfHits,
				totalOppTorps > 0 ? sumOppLaunchRange / totalOppTorps : 0.0);
		out.printf(Locale.ROOT,
				"  ACOUSTICS & SAFETY: ourPings/g=%.1f, oppPings/g=%.1f | ourEnvDmg=%d, oppEnvDmg=%d | avgWin=%.0fs | CPU avg=%dms max=%dms forf=%d%n",
				(double) totalSubPings / games, (double) totalOppPings / games, totalEnvDmgSub, totalEnvDmgOpp,
				wins > 0 ? (sumWinTicks / (double) wins) / 50.0 : 0.0, sumCpuMs / games, maxCpuMs, forfeits);

		if (verboseLosses) {
			for (GameStats g : results) {
				if (g.winnerSide <= 0) {
					out.printf(Locale.ROOT,
							"    [G%02d %s %s] seed=%016x t=%ds hp=%d/%d torps=%d/%d pings=%d/%d envDmg=%d status='%s' oppStatus='%s'%n",
							g.gameNum, g.winnerSide < 0 ? "LOSS" : "DRAW", g.reason, g.seed, g.ticks / 50, g.hpSub,
							g.hpOpp, g.firedSub, g.firedOpp, g.pingsSub, g.pingsOpp, g.envDmgSub,
							g.lastStatusSubOnLoss, g.oppStatusSample);
					for (TorpTrack t : g.subTorps) {
						out.printf(Locale.ROOT,
								"      ourTorp#%d launchR=%.0fm minEnemyHull=%.0fm det=%s dmgEnemy=%d dmgSelf=%d fuel=%.0fs%n",
								t.id, t.launchRange, t.minDistToEnemyHull, t.detonated, t.damageToEnemy, t.damageToSelf,
								t.finalFuel);
					}
				}
			}
		}
	}

	private static GameStats playOne(
		int gameNum, long seed, ResolvedController sub, ResolvedController opp, int maxTicks, PrintStream traceOut) {
		boolean swap = (gameNum % 2 == 0);
		int subSlot = swap ? 1 : 0;
		int oppSlot = swap ? 0 : 1;
		ResolvedController c0 = swap ? opp : sub;
		ResolvedController c1 = swap ? sub : opp;

		MatchConfig config = MatchConfig.withDefaults(seed).withMatchDurationTicks(maxTicks);
		var world = new WorldGenerator().generate(config);
		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		sim.setControllerLimits(ControllerLimits.leagueDefaults());

		List<SubmarineController> controllers = List.of(c0.factory().get(), c1.factory().get());
		List<VehicleConfig> vehicles = List.of(c0.vehicleConfig(), c1.vehicleConfig());

		final int[] prevHp = {config.startingHp(), config.startingHp()};
		final int[] pings = {0, 0};
		final int[] envDmg = {0, 0};
		final String[] lastStatus = {"", ""};

		class LiveTorp {
			final int id;
			final int owner;
			final double launchRange;
			final long launchTick;
			double minEnemyDist = Double.POSITIVE_INFINITY;
			double minOwnDist = Double.POSITIVE_INFINITY;
			double lastSpeed;
			double lastFuel;
			boolean detonated;
			int dmgEnemy;
			int dmgSelf;

			LiveTorp(int id, int owner, double launchRange, long launchTick) {
				this.id = id;
				this.owner = owner;
				this.launchRange = launchRange;
				this.launchTick = launchTick;
			}
		}

		final Map<Integer, LiveTorp> liveTorps = new HashMap<>();
		final List<LiveTorp> allTorps = new ArrayList<>();

		sim.run(world, controllers, vehicles, new SimulationListener() {
			@Override
			public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
				if (subs.size() < 2) {
					return;
				}
				SubmarineSnapshot s0 = subs.get(0);
				SubmarineSnapshot s1 = subs.get(1);
				if (s0.pingRequested()) {
					pings[0]++;
				}
				if (s1.pingRequested()) {
					pings[1]++;
				}
				if (s0.hp() > 0) {
					lastStatus[0] = s0.status();
				}
				if (s1.hp() > 0) {
					lastStatus[1] = s1.status();
				}

				int drop0 = Math.max(0, prevHp[0] - s0.hp());
				int drop1 = Math.max(0, prevHp[1] - s1.hp());
				prevHp[0] = s0.hp();
				prevHp[1] = s1.hp();

				List<LiveTorp> detonatedThisTick = new ArrayList<>();
				double subDist = s0.pose().position().distanceTo(s1.pose().position());

				for (TorpedoSnapshot ts : torps) {
					LiveTorp lt = liveTorps.get(ts.id());
					if (lt == null) {
						lt = new LiveTorp(ts.id(), ts.ownerId(), subDist, tick);
						liveTorps.put(ts.id(), lt);
						allTorps.add(lt);
					}
					SubmarineSnapshot enemySnap = (ts.ownerId() == 0) ? s1 : s0;
					SubmarineSnapshot ownSnap = (ts.ownerId() == 0) ? s0 : s1;
					Vec3 tp = ts.pose().position();
					lt.minEnemyDist = Math.min(lt.minEnemyDist, HullGeometry.distanceToHull(tp, enemySnap));
					lt.minOwnDist = Math.min(lt.minOwnDist, HullGeometry.distanceToHull(tp, ownSnap));
					lt.lastSpeed = ts.speed();
					lt.lastFuel = ts.fuelRemaining();
					if (ts.detonated() && !lt.detonated) {
						lt.detonated = true;
						detonatedThisTick.add(lt);
					}
				}

				if (traceOut != null && (tick % 250 == 0 || !detonatedThisTick.isEmpty())) {
					SubmarineSnapshot us = subs.get(subSlot);
					SubmarineSnapshot them = subs.get(oppSlot);
					Vec3 up = us.pose().position();
					Vec3 tp = them.pose().position();
					double bDist = config.battleArea().distanceToBoundary(up.x(), up.y());
					StringBuilder sb = new StringBuilder();
					for (TorpedoSnapshot ts : torps) {
						if (ts.ownerId() == oppSlot) {
							double dUs = HullGeometry.distanceToHull(ts.pose().position(), us);
							sb.append(String.format(Locale.ROOT, " [oppT#%d d=%.0fm z=%.0f v=%.1f f=%.0fs]", ts.id(),
									dUs, ts.pose().position().z(), ts.speed(), ts.fuelRemaining()));
						} else {
							double dThem = HullGeometry.distanceToHull(ts.pose().position(), them);
							sb.append(String.format(Locale.ROOT, " [ourT#%d d=%.0fm v=%.1f f=%.0fs]", ts.id(), dThem,
									ts.speed(), ts.fuelRemaining()));
						}
					}
					double usFloor = world.terrain().elevationAt(up.x(), up.y());
					traceOut.printf(Locale.ROOT,
							"t=%4ds subDist=%4.0fm | US(hp=%d pos=%.0f,%.0f,%.0f flr=%.0f v=%.1f hdg=%3.0f bDist=%.0f '%s') | OPP(hp=%d z=%.0f v=%.1f hdg=%3.0f '%s')%s%n",
							tick / 50, subDist, us.hp(), up.x(), up.y(), up.z(), usFloor, us.speed(),
							Math.toDegrees(us.pose().heading()), bDist, us.status(), them.hp(), tp.z(), them.speed(),
							Math.toDegrees(them.pose().heading()), them.status(), sb);
				}

				// Attribute HP drops this tick to any torpedo blast within 55m, otherwise environmental (terrain/pressure)
				if (drop0 > 0) {
					LiveTorp cause = findBlastCause(detonatedThisTick, torps, s0);
					if (cause != null) {
						if (cause.owner == 0) {
							cause.dmgSelf += drop0;
						} else {
							cause.dmgEnemy += drop0;
						}
					} else {
						envDmg[0] += drop0;
					}
				}
				if (drop1 > 0) {
					LiveTorp cause = findBlastCause(detonatedThisTick, torps, s1);
					if (cause != null) {
						if (cause.owner == 1) {
							cause.dmgSelf += drop1;
						} else {
							cause.dmgEnemy += drop1;
						}
					} else {
						envDmg[1] += drop1;
					}
				}
			}

			private LiveTorp findBlastCause(
				List<LiveTorp> dets, List<TorpedoSnapshot> snaps, SubmarineSnapshot victim) {
				for (LiveTorp lt : dets) {
					for (TorpedoSnapshot ts : snaps) {
						if (ts.id() == lt.id) {
							if (HullGeometry.distanceToHull(ts.pose().position(), victim) <= 55.0) {
								return lt;
							}
						}
					}
				}
				return null;
			}

			@Override
			public void onMatchEnd() {
			}
		});

		var out = sim.matchOutcome();
		var rSub = out.controllers().get(subSlot);
		var rOpp = out.controllers().get(oppSlot);
		boolean subAlive = rSub.hp() > 0 && !rSub.forfeited();
		boolean oppAlive = rOpp.hp() > 0 && !rOpp.forfeited();
		int winnerSide = 0;
		String reason;
		if (subAlive && !oppAlive) {
			winnerSide = 1;
			reason = rOpp.forfeited() ? "FORFEIT" : "KILL";
		} else if (oppAlive && !subAlive) {
			winnerSide = -1;
			reason = rSub.forfeited() ? "FORFEIT" : "KILL";
		} else if (!subAlive) {
			reason = "MUTUAL";
		} else {
			reason = "TIMEOUT";
		}

		List<TorpTrack> subTorps = new ArrayList<>();
		List<TorpTrack> oppTorps = new ArrayList<>();
		for (LiveTorp lt : allTorps) {
			TorpTrack rec = new TorpTrack(lt.id, lt.owner, lt.launchRange, lt.launchTick, lt.minEnemyDist,
					lt.minOwnDist, lt.lastSpeed, lt.lastFuel, lt.detonated, lt.dmgEnemy, lt.dmgSelf);
			if (lt.owner == subSlot) {
				subTorps.add(rec);
			} else {
				oppTorps.add(rec);
			}
		}

		return new GameStats(gameNum, seed, swap, winnerSide, reason, out.tick() + 1, rSub.hp(), rOpp.hp(),
				rSub.torpedoesFired(), rOpp.torpedoesFired(), pings[subSlot], pings[oppSlot], envDmg[subSlot],
				envDmg[oppSlot], rSub.cpuNanos() / 1_000_000L, rSub.forfeitReason(), lastStatus[subSlot],
				lastStatus[oppSlot], subTorps, oppTorps);
	}
}
