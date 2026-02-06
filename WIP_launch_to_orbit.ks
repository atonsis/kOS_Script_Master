// launch_to_orbit.ks
// Simple early-career launch + coast-to-Ap + circularize (no maneuver nodes required)

CLEARSCREEN.
PRINT "Simple Launch to Orbit (no nodes)".

// ----------------------------
// User Inputs
// ----------------------------
SET defaultAlt TO 120.
SET defaultInc   TO 0.

PRINT "".
PRINT "Target apoapsis/periapsis altitude in km (default " + defaultAlt + "): ".
SET inAlt TO TERMINAL:INPUT.
IF inAlt = "" { SET tgtAlt TO defaultAlt. } ELSE { SET tgtAlt TO inAlt:TONUMBER. }

PRINT "Target inclination in degrees (default " + defaultInc + "): ".
SET inInc TO TERMINAL:INPUT.
IF inInc = "" { SET tgtInc TO defaultInc. } ELSE { SET tgtInc TO inInc:TONUMBER. }

SET tgtAlt TO tgtAlt * 1000.

// ----------------------------
// Helpers
// ----------------------------
FUNCTION CLAMP {
  PARAMETER x, lo, hi.
  IF x < lo { RETURN lo. }
  IF x > hi { RETURN hi. }
  RETURN x.
}

// Compute a reasonable launch azimuth for the requested inclination.
// NOTE: From KSC (near equator) this works well. From higher latitudes,
// you cannot reach inclinations lower than your latitude without a plane change.
FUNCTION LAUNCH_AZIMUTH {
  PARAMETER incDeg.

  SET latDeg TO SHIP:LATITUDE.
  SET latRad TO latDeg * CONSTANT():DEG2RAD.
  SET incAbs TO ABS(incDeg).
  SET incRad TO incAbs * CONSTANT():DEG2RAD.

  // Guard: if cos(lat) ~ 0 (near poles) this formula is ill-conditioned
  IF ABS(COS(latRad)) < 0.01 {
    RETURN 90. // best effort: due east
  }

  // sin(A) = cos(i) / cos(lat)
  SET ratio TO COS(incRad) / COS(latRad).
  SET ratio TO CLAMP(ratio, -1, 1).

  SET A TO ARCSIN(ratio) * CONSTANT():RAD2DEG. // A in degrees, 0..90-ish for prograde cases

  // Choose north-of-east for positive inc, south-of-east for negative inc
  IF incDeg >= 0 {
    RETURN A.            // e.g. 60 = NE for 30 deg inc at equator
  } ELSE {
    RETURN 180 - A.      // e.g. 120 = SE for -30 deg inc
  }
}

// Very simple autostage for common early stacks (LF/Ox and/or solids).
FUNCTION AUTOSTAGE {
  // If current stage has essentially no thrust available (or no fuel), stage.
  // This is intentionally conservative to avoid rapid staging.
  IF (SHIP:MAXTHRUST = 0) { RETURN. }

  // If engines are lit but thrust is low, it might be flameout or empty.
  // Also check stage fuels where available.
  SET lf  TO STAGE:LIQUIDFUEL.
  SET ox  TO STAGE:OXIDIZER.
  SET sf  TO STAGE:SOLIDFUEL.

  // Solid stage empty
  IF (sf >= 0) AND (sf < 0.1) AND (SHIP:AVAILABLETHRUST < 1) {
    STAGE.
    WAIT 0.2.
    RETURN.
  }

  // Liquid stage empty (both near zero)
  IF (lf >= 0) AND (ox >= 0) AND (lf < 0.1) AND (ox < 0.1) AND (SHIP:AVAILABLETHRUST < 1) {
    STAGE.
    WAIT 0.2.
    RETURN.
  }
}

// ----------------------------
// Launch Setup
// ----------------------------
SET az TO LAUNCH_AZIMUTH(tgtInc).

PRINT "".
PRINT "Target Altitude: " + tgtAlt + " km".
PRINT "Target Inclination: " + tgtInc + " deg".
PRINT "Computed Launch Azimuth: " + ROUND(az,1) + " deg".

// Recommend if user asks for too-low inclination at nonzero latitude
IF ABS(tgtInc) < ABS(SHIP:LATITUDE) {
  PRINT "Note: Inclinations lower than launch latitude usually require plane change.".
}

LOCK STEERING TO HEADING(az, 90).

SAS OFF.
RCS OFF.

PRINT "".
PRINT "Press ENTER to launch.".
SET dummy TO TERMINAL:INPUT.

lock THROTTLE TO 1.
STAGE.           // ignite first stage


WAIT 0.5.

// ----------------------------
// Ascent / Gravity Turn
// ----------------------------
// Basic profile:
// - Hold near vertical initially
// - Start pitching down after a little speed/altitude
// - Reach near-horizontal by ~45 km (tweak as needed for your rockets)

SET turnStartAlt TO 250.     // meters
SET turnEndAlt   TO 45000.   // meters
SET minPitch     TO 5.       // degrees (don’t go perfectly 0, keeps control a bit safer)

UNTIL SHIP:APOAPSIS >= tgtAlt {

  // Autostage (optional but useful)
  AUTOSTAGE().

  SET alt TO SHIP:ALTITUDE.

  // Gravity turn pitch as a function of altitude
  IF alt < turnStartAlt {
    SET pitchCmd TO 90.
  } ELSE {
    SET frac TO (alt - turnStartAlt) / (turnEndAlt - turnStartAlt).
    SET frac TO CLAMP(frac, 0, 1).
    // linearly go from 90 -> minPitch
    SET pitchCmd TO 90 - frac * (90 - minPitch).
  }

  LOCK STEERING TO HEADING(az, pitchCmd).

  // Optional: throttle back if you want to reduce stress; keep simple by leaving at 1.0

  PRINT "ALT " + ROUND(alt,0) + "m  " +
        "AP " + ROUND(SHIP:APOAPSIS/1000,1) + "km  " +
        "PE " + ROUND(SHIP:PERIAPSIS/1000,1) + "km  " +
        "PITCH " + ROUND(pitchCmd,1) AT (0, 18).

  WAIT 0.1.
}

lock THROTTLE TO 0.
PRINT "".
PRINT "Target apoapsis reached. Coasting to near apoapsis...".

// ----------------------------
// Coast to Apoapsis
// ----------------------------
// Wait until close to Ap. Tune lead time as desired.
SET leadTime TO 25. // seconds before Ap to start burn

LOCK STEERING TO PROGRADE.

UNTIL ETA:APOAPSIS < leadTime {
  AUTOSTAGE().
  PRINT "Coast: ETA:AP " + ROUND(ETA:APOAPSIS,1) + "s  " +
        "AP " + ROUND(SHIP:APOAPSIS/1000,1) + "km  " +
        "PE " + ROUND(SHIP:PERIAPSIS/1000,1) + "km" AT (0, 18).
  WAIT 0.2.
}

PRINT "".
PRINT "Circularizing...".

// ----------------------------
// Circularization Burn (no nodes)
// ----------------------------
// Burn prograde near Ap until periapsis altitude is near target.
// Throttle down as Pe approaches target to avoid overshoot.

LOCK THROTTLE TO 1.
LOCK STEERING TO PROGRADE.

SET peTarget TO tgtAlt - 500. // stop a hair early; change to 0 if you want exact

UNTIL (SHIP:PERIAPSIS >= peTarget) OR (ETA:APOAPSIS < -5) {

  AUTOSTAGE().

  SET pe TO SHIP:PERIAPSIS.

  // Simple throttle taper as Pe gets close
  SET remaining TO (peTarget - pe).
  IF remaining < 20000 { LOCK THROTTLE TO 0.6. }
  IF remaining < 10000 { LOCK THROTTLE TO 0.35. }
  IF remaining <  4000 { LOCK THROTTLE TO 0.18. }
  IF remaining <  1500 { LOCK THROTTLE TO 0.10. }

  PRINT "Burn: ETA:AP " + ROUND(ETA:APOAPSIS,1) + "s  " +
        "AP " + ROUND(SHIP:APOAPSIS/1000,1) + "km  " +
        "PE " + ROUND(SHIP:PERIAPSIS/1000,1) + "km  " +
        "THR " + ROUND(THROTTLE,2) AT (0, 18).

  WAIT 0.1.
}

LOCK THROTTLE TO 0.
PRINT "".
PRINT "Done. Current Orbit: AP " + ROUND(SHIP:APOAPSIS/1000,2) + "km, PE " + ROUND(SHIP:PERIAPSIS/1000,2) + "km".
PRINT "If PE is low, wait one orbit and repeat a short prograde burn at Ap.".
