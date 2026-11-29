# Gemini Carbon 4 (`searobots-gemini-carbon4`)

Clean-room autonomous attack submarine (`GeminiCarbonSubmarine`, short name `C4`) and torpedo controller (`GeminiCarbonTorpedo`) built for the [SeaRobots](https://github.com/thegreystone/searobots) AI League.

## Architecture & Tactics

- **4-State Extended Kalman Filter (`TargetTracker`)**: Fuses active 3D sonar returns (with inter-fix finite-difference velocity), proximity-fuse `ExplosionEvent` hull fixes, high-SNR enemy active-ping bearing spikes, passive TMA estimates, and navigable-water bounds.
- **Low-Drag 23 m/s 3D Torpedo Guidance (`GeminiCarbonTorpedo`)**: Excludes the launching submarine via a kinematic safety bubble, runs a range-adaptive 1 Hz 3D Alpha-Beta filter with smooth cruise fin gains to sustain full `23.0 m/s` powered speed, cancels ocean-current crab drift, climbs ridges via a 680 m horizon-angle scanner, modulates throttle inside the turn circle to prevent overshoot orbits, and pairs asymmetric Hammer (`5.0 m`) & Executioner (`9.5 m`) fuses with range-rate-verified CPA salvage detonation.
- **Outbound-Aware Multi-Torpedo Threat Tracking (`ThreatTracker`)**: Tracks friendly outbound weapons via 2% active range gating and passive angular cones while detecting incoming enemy torpedoes across thermoclines down to the `8 dB` classification floor and filtering spent coasting torpedoes.
- **Curved Turn-Trajectory Safety & Anchored 3D Evasion (`GeminiCarbonSubmarine`)**: Integrates the submarine's physical turn semicircle (`traceTurnArc`) to avoid islands and arena boundaries at flank speed, uses dual-lead critically-damped yaw/pitch controllers matched to hull rotational inertia, executes un-baffled non-cavitating post-salvo Shoot-and-Scoot, and pairs `172°` dead-away outruns with anchored 3D terminal S-breaks.

## Commands

```bash
mvn test
mvn -Pcheck
mvn -Panalyze
mvn -Pmatch33 -Dopponent=all
mvn -Pwatch -Dopponent=claude
```
