package se.hirt.searobots.sub.geminicarbon;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.ThermalLayer;
import se.hirt.searobots.api.Vec3;

import java.util.List;

/**
 * Clean-room mathematical, kinematic, hull-geometry, and acoustic utilities derived from SeaRobots
 * physics.
 */
final class NavMath {

	/** Submarine stall angle is 25 deg out of 45 deg max deflection -> peak lift at 25/45 = 0.5556. */
	static final double SUB_MAX_FIN = 25.0 / 45.0;

	/** Torpedo stall angle is 30 deg out of 45 deg max deflection -> peak lift at 30/45 = 0.6667. */
	static final double TORP_MAX_FIN = 30.0 / 45.0;

	/** Nominal powered cruise speed of a torpedo in straight flight (m/s). */
	static final double TORPEDO_CRUISE_SPEED = 22.6;

	/** Maximum submarine speed in straight level flight (m/s). */
	static final double SUB_MAX_SPEED = 15.0;

	private NavMath() {
	}

	static double normalizeAngle(double radians) {
		double a = radians % (2.0 * Math.PI);
		return a < 0.0 ? a + 2.0 * Math.PI : a;
	}

	static double angleDiff(double from, double to) {
		double diff = (to - from) % (2.0 * Math.PI);
		if (diff > Math.PI) {
			diff -= 2.0 * Math.PI;
		} else if (diff < -Math.PI) {
			diff += 2.0 * Math.PI;
		}
		return diff;
	}

	static double bearingTo(double fromX, double fromY, double toX, double toY) {
		return normalizeAngle(Math.atan2(toX - fromX, toY - fromY));
	}

	static double horizDist(double x1, double y1, double x2, double y2) {
		return Math.hypot(x2 - x1, y2 - y1);
	}

	/**
	 * Exact cavitation onset speed for a standard submarine at depth {@code z} (negative metres).
	 */
	static double cavitationSpeedAtDepth(double z) {
		return 5.0 + 0.02 * Math.max(0.0, -z);
	}

	/**
	 * Steady-state horizontal turn radius (metres) of a torpedo at water-relative speed {@code v}
	 * using optimal non-stalling rudder deflection.
	 */
	static double torpedoTurnRadius(double speed) {
		double v = Math.max(4.0, speed);
		return 19.88 / v + 7.95 * v;
	}

	/**
	 * Steady-state horizontal turn radius (metres) of an undamaged submarine at speed {@code v}
	 * using optimal non-stalling rudder deflection.
	 */
	static double subTurnRadius(double speed) {
		double v = Math.max(1.5, Math.abs(speed));
		return 222.4 / v + 11.12 * v;
	}

	/**
	 * Approximate distance from a torpedo bow point {@code (bx, by, bz)} to a submarine's
	 * 38m x 5.5m x 4.5m hull ellipsoid centered at {@code (sx, sy, sz)} with heading {@code sh}.
	 */
	static double approxDistanceToSubHull(
		double bx, double by, double bz, double sx, double sy, double sz, double subHeading) {
		double dx = bx - sx;
		double dy = by - sy;
		double dz = bz - sz;
		if (!Double.isFinite(subHeading)) {
			// Conservative spherical fallback when target heading is unknown
			return Math.max(0.0, Math.sqrt(dx * dx + dy * dy + dz * dz) - 8.0);
		}
		double sinH = Math.sin(subHeading);
		double cosH = Math.cos(subHeading);
		double localFwd = dx * sinH + dy * cosH;
		double localRight = dx * cosH - dy * sinH;
		double localUp = dz;

		// Clamp nearest point onto ellipsoid axes (38, 5.5, 4.5)
		double nf = localFwd / 38.0;
		double nr = localRight / 5.5;
		double nu = localUp / 4.5;
		double norm = Math.sqrt(nf * nf + nr * nr + nu * nu);
		if (norm <= 1.0) {
			return 0.0;
		}
		double qf = localFwd / norm;
		double qr = localRight / norm;
		double qu = localUp / norm;
		return Math.sqrt((localFwd - qf) * (localFwd - qf) + (localRight - qr) * (localRight - qr)
				+ (localUp - qu) * (localUp - qu));
	}

	/**
	 * Solves 3D constant-velocity intercept time {@code t >= 0} such that
	 * {@code |relPos + targetVel * t| = weaponSpeed * t}. Falls back to closest-approach time if
	 * target outruns weaponSpeed.
	 */
	static double solveInterceptTime(
		double rx, double ry, double rz, double tvx, double tvy, double tvz, double weaponSpeed) {
		double distSq = rx * rx + ry * ry + rz * rz;
		if (distSq < 1.0) {
			return 0.0;
		}
		double vSq = tvx * tvx + tvy * tvy + tvz * tvz;
		double wSq = weaponSpeed * weaponSpeed;
		double a = vSq - wSq;
		double b = 2.0 * (rx * tvx + ry * tvy + rz * tvz);
		double c = distSq;

		if (Math.abs(a) < 1e-6) {
			if (b < -1e-6) {
				return -c / b;
			}
			return Math.sqrt(distSq) / Math.max(1.0, weaponSpeed);
		}

		double disc = b * b - 4.0 * a * c;
		if (disc < 0.0) {
			return Math.sqrt(distSq) / Math.max(1.0, weaponSpeed);
		}
		double sqrtDisc = Math.sqrt(disc);
		double t1 = (-b - sqrtDisc) / (2.0 * a);
		double t2 = (-b + sqrtDisc) / (2.0 * a);
		double best = Double.POSITIVE_INFINITY;
		if (t1 > 0.05 && t1 < best) {
			best = t1;
		}
		if (t2 > 0.05 && t2 < best) {
			best = t2;
		}
		if (!Double.isFinite(best)) {
			return Math.sqrt(distSq) / Math.max(1.0, weaponSpeed);
		}
		return Math.min(best, 260.0);
	}

	/**
	 * Verifies that ejecting a torpedo along the submarine's ACTUAL current bow orientation
	 * {@code (ownHeading, ownPitch)} will not strike rising seabed in front of the submarine
	 * (preventing point-blank terrain blowback!).
	 */
	static boolean isTubeExitSafeFromTerrain(
		TerrainMap terrain, Vec3 ownPos, double ownHeading, double ownPitch) {
		if (terrain == null) {
			return true;
		}
		double localFloor = terrain.elevationAt(ownPos.x(), ownPos.y());
		if (ownPos.z() - localFloor < 38.0) {
			return false;
		}
		if (ownPitch < Math.toRadians(-12.0) && ownPos.z() - localFloor < 68.0) {
			return false;
		}
		double sinH = Math.sin(ownHeading);
		double cosH = Math.cos(ownHeading);
		double sinP = Math.sin(ownPitch);
		for (double d = 25.0; d <= 350.0; d += 25.0) {
			double x = ownPos.x() + sinH * d;
			double y = ownPos.y() + cosH * d;
			// Account for 2.9s tube transit + pitch pull-up inertia before climb begins
			double climbGain = d > 110.0 ? (d - 110.0) * 0.16 : 0.0;
			double projZ = ownPos.z() + sinP * Math.min(d, 135.0) + climbGain;
			double floor = terrain.elevationAt(x, y);
			if (floor > -24.0 || projZ - floor < 26.0) {
				return false;
			}
		}
		return true;
	}

	/**
	 * Checks whether a torpedo corridor from {@code (x1, y1, z1)} to {@code (x2, y2, z2)} avoids
	 * islands and ultra-shallow reefs (&gt; -15m) that a torpedo cannot climb over, plus immediate
	 * muzzle-blocking rock within 150m of the submarine. Underwater ridges deeper than -20m are
	 * climbed automatically by {@link GeminiCarbonTorpedo}.
	 */
	static boolean hasTorpedoCorridor(
		TerrainMap terrain, double x1, double y1, double z1, double x2, double y2, double z2) {
		if (terrain == null) {
			return true;
		}
		double dist = horizDist(x1, y1, x2, y2);
		if (dist < 40.0) {
			return true;
		}
		int steps = Math.max(4, (int) Math.ceil(dist / 45.0));
		int reefSamples = 0;
		for (int i = 1; i < steps; i++) {
			double t = (double) i / steps;
			double sx = x1 + (x2 - x1) * t;
			double sy = y1 + (y2 - y1) * t;
			double floor = terrain.elevationAt(sx, sy);
			// Only land or very shallow reefs (> -15m) physically block a climbing torpedo
			if (floor > -15.0) {
				reefSamples++;
				if (floor >= -6.0 || reefSamples >= 3) {
					return false;
				}
			}
			// Immediate muzzle zone (first 150m): ensure we aren't firing directly into a steep wall
			double dFromStart = dist * t;
			if (dFromStart < 150.0 && floor > z1 + 10.0 && floor > -35.0) {
				return false;
			}
		}
		return true;
	}

	/**
	 * Estimates acoustic occlusion penalty (dB) along the ray between two 3D points.
	 */
	static double terrainOcclusionDb(TerrainMap terrain, Vec3 src, Vec3 dst) {
		if (terrain == null) {
			return 0.0;
		}
		double dx = dst.x() - src.x();
		double dy = dst.y() - src.y();
		double dist = Math.hypot(dx, dy);
		if (dist < 10.0) {
			return 0.0;
		}
		double step = Math.max(20.0, terrain.getCellSize() * 2.0);
		int samples = Math.max(2, (int) Math.ceil(dist / step));
		double scale = step / terrain.getCellSize();
		double totalDb = 0.0;
		for (int i = 1; i < samples; i++) {
			double t = (double) i / samples;
			double floor = terrain.elevationAt(src.x() + dx * t, src.y() + dy * t);
			double lineZ = src.z() + (dst.z() - src.z()) * t;
			if (floor > lineZ) {
				if (floor >= 0.0) {
					totalDb += 30.0 * scale;
				} else {
					totalDb += 15.0 * scale * Math.min(1.0, (floor - lineZ) / 50.0);
				}
			}
		}
		return totalDb;
	}

	/**
	 * Computes one-way thermocline transmission penalty/bonus (dB) between two depths.
	 */
	static double thermoclineLossDb(double z1, double z2, List<ThermalLayer> layers) {
		if (layers == null || layers.isEmpty()) {
			return 0.0;
		}
		double total = 0.0;
		for (ThermalLayer layer : layers) {
			double top = layer.top();
			double bottom = layer.bottom();
			boolean a1 = z1 > top;
			boolean b1 = z1 < bottom;
			boolean a2 = z2 > top;
			boolean b2 = z2 < bottom;
			if ((a1 && a2) || (b1 && b2)) {
				total -= 2.0;
			} else {
				double penalty = Math.clamp(3.0 + 0.5 * layer.gradient(), 5.0, 12.0);
				if (a1 != a2 && b1 != b2) {
					total += penalty;
				} else if (layer.thickness() < 1.0) {
					total += penalty;
				} else {
					double c1 = Math.clamp(z1, bottom, top);
					double c2 = Math.clamp(z2, bottom, top);
					total += penalty * (Math.abs(c1 - c2) / layer.thickness());
				}
			}
		}
		return total;
	}

	/**
	 * Clamps a 2D point softly inside the battle area with the given safety margin (metres).
	 */
	static double[] clampInsideBattleArea(BattleArea area, double x, double y, double margin) {
		if (area == null) {
			return new double[] {x, y};
		}
		return switch (area) {
		case BattleArea.Circular(var r) -> {
			double maxR = Math.max(100.0, r - margin);
			double d = Math.hypot(x, y);
			if (d > maxR && d > 1e-6) {
				double s = maxR / d;
				yield new double[] {x * s, y * s};
			}
			yield new double[] {x, y};
		}
		case BattleArea.Rectangular(var hw, var hh) -> {
			double mx = Math.max(100.0, hw - margin);
			double my = Math.max(100.0, hh - margin);
			yield new double[] {Math.clamp(x, -mx, mx), Math.clamp(y, -my, my)};
		}
		};
	}
}
