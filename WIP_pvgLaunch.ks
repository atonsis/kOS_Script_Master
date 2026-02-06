// RSS/RO/RP-1 PVG Launch Script — continuous-burn to 200 km, with fallback circ
// Author: Atonsis
// PVG guidance, autostaging, ullage + spool-up, Kerbalism re-ignite, thrust-gate abort.
// Attempts a single continuous burn to circular orbit; if not possible, minimizes the cleanup burn.

// ---------------------------------------------------------------------------
// CONFIG
// ---------------------------------------------------------------------------
GLOBAL TARGET_ALT_KM IS 200.      // default parking orbit: 200 km
GLOBAL TARGET_INC_DEG IS 28.5.    // change per pad
GLOBAL USE_CONTRACT_INPUT IS TRUE.

// PVG weights
GLOBAL W_EN   IS 1.0.
GLOBAL W_HMAG IS 0.8.
GLOBAL W_HDIR IS 0.9.

// Ascent shaping
GLOBAL TURN_START_ALT IS 1500.     // (m)
GLOBAL ETAAP_MIN  IS 70.           // early-climb AP ETA band
GLOBAL ETAAP_MAX  IS 120.

// Continuous circularization shaping
GLOBAL CONT_CIRC_ENABLED IS TRUE.
GLOBAL CONT_SW_ALT   IS 140000.    // start “on-the-fly circularization” above this alt (m)
GLOBAL CONT_ETA_MIN  IS 6.0.       // hold AP ETA in [6,10]s during circularization push
GLOBAL CONT_ETA_MAX  IS 10.0.
GLOBAL PE_GOAL_SLOP  IS 1500.      // stop when Pe within 1.5 km of target radius
GLOBAL VS_SLOP       IS 5.0.       // vertical speed within ±5 m/s for MECO

// Engine/ops
GLOBAL ULLAGE_SEC IS 1.5.
GLOBAL SPOOL_SEC  IS 1.2.
GLOBAL THRUST_GATE_FRAC IS 0.30.   // ≥30% weight at pad
GLOBAL REIGNITE_RETRIES IS 2.

// Node/circ tolerances
GLOBAL CIRC_TOL_DV IS 1.0.

// Atmosphere guards
GLOBAL PITCH_LIMIT_ATMO IS 0.0.
GLOBAL MAX_AOA_DEG IS 10.0.

// ---------------------------------------------------------------------------
// MATH
// ---------------------------------------------------------------------------
FUNCTION NORMV { PARAMETER v. IF v:MAG = 0 { RETURN V(0,0,0). } RETURN v / v:MAG. }.
FUNCTION CLAMP { PARAMETER x,a,b. IF x<a {RETURN a.} IF x>b {RETURN b.} RETURN x. }.
FUNCTION WRAP360 { PARAMETER a. LOCAL r IS a - FLOOR(a/360)*360. IF r<0 {SET r TO r+360.} RETURN r. }.
FUNCTION DEG2RAD { PARAMETER d. RETURN d * CONSTANT:DEGTORAD. }.
FUNCTION RAD2DEG { PARAMETER r. RETURN r * CONSTANT:RADTODEG. }.

// ---------------------------------------------------------------------------
// ENV/VEHICLE HELPERS
// ---------------------------------------------------------------------------
FUNCTION mu    { RETURN SHIP:BODY:MU. }.
FUNCTION rBody { RETURN SHIP:BODY:RADIUS. }.

FUNCTION aggEngines {
  LIST ENGINES IN el.
  LOCAL thrust IS 0. LOCAL wIsp IS 0.
  FOR e IN el { IF e:THRUSTLIMIT > 0 { SET thrust TO thrust + e:MAXTHRUST. SET wIsp TO wIsp + e:MAXTHRUST*e:ISP. } }.
  IF thrust <= 0 { RETURN V(0,300,0). }.
  LOCAL isp IS wIsp / thrust.
  LOCAL mdot IS thrust / (isp * CONSTANT:G0).
  RETURN V(thrust, isp, mdot). // (N, s, kg/s)
}.

GLOBAL LAST_THRUST IS 0.
FUNCTION maybeStage {
  PARAMETER frac IS 0.22.
  LOCAL cur IS SHIP:AVAILABLETHRUSTAT(1.0).
  IF cur > 0 { SET LAST_THRUST TO MAX(LAST_THRUST, cur). }.
  IF cur < frac * MAX(LAST_THRUST,1) {
    PRINT "Auto-stage..." AT(0,7).
    STAGE. WAIT 0.6.
    SET LAST_THRUST TO SHIP:AVAILABLETHRUSTAT(1.0).
  }.
}.

FUNCTION ullagePulse {
  PARAMETER secs IS ULLAGE_SEC.
  RCS ON.
  IF SHIP:CONTROL:HASFIELDS("FORE") {
    SET SHIP:CONTROL:FORE TO 1. WAIT secs. SET SHIP:CONTROL:FORE TO 0.
  } ELSE {
    SET SHIP:CONTROL:Z TO 1. WAIT secs. SET SHIP:CONTROL:Z TO 0.
  }.
}.

FUNCTION tryIgniteAll {
  LIST ENGINES IN el.
  FOR e IN el { e:SHUTDOWN(). WAIT 0.05. e:ACTIVATE(). }.
}.

FUNCTION abortSafing {
  PRINT "ABORT: safing vehicle.".
  LOCK THROTTLE TO 0.
  STAGELOCK.
  LIST ENGINES IN el. FOR e IN el { e:SHUTDOWN(). }.
  SAS ON. RCS OFF.
}.

// ---------------------------------------------------------------------------
// PAD COUNTDOWN (thrust gate, ullage, spool)
// ---------------------------------------------------------------------------
FUNCTION countdownPVG {
  PARAMETER liftoffHeading IS 90.
  SAS OFF. RCS ON. STAGELOCK. LOCK THROTTLE TO 0.
  CLEARSCREEN. PRINT "Terminal Count (PVG) T-00:30".

  FROM { LOCAL t IS 30. } UNTIL t=0 STEP { SET t TO t-1. } DO {
    IF t=20 {
      PRINT "T-20: Gimbal check".
      LIST ENGINES IN el.
      FOR e IN el { PRINT "  " + e:TAG + " gimbal=" + e:HASGIMBAL + (e:HASGIMBAL (" range " + ROUND(e:GIMBALRANGE,1) + "°") : ""). }.
    }.
    IF t=10 { PRINT "T-10: Final checks...". }.
    IF t=5  { PRINT "T-5: Ullage + spool prep". ullagePulse(ULLAGE_SEC). LOCK THROTTLE TO 0.40. }.
    IF t=3  { LOCK THROTTLE TO 1. }.
    PRINT "T-00:" + (t<10 +t : t). WAIT 1.
  }.

  tryIgniteAll(). WAIT SPOOL_SEC.
  SET LAST_THRUST TO SHIP:AVAILABLETHRUSTAT(1.0).
  IF LAST_THRUST < THRUST_GATE_FRAC * SHIP:MASS * CONSTANT:G0 {
    PRINT "Pad thrust gate FAIL. Aborting.". abortSafing(). RETURN FALSE.
  }.

  STAGELOCK OFF.
  LOCK STEERING TO HEADING(liftoffHeading, 90).
  STAGE. PRINT "Liftoff.".
  RETURN TRUE.
}.

// ---------------------------------------------------------------------------
// PVG TARGETS & CONTROL
// ---------------------------------------------------------------------------
FUNCTION target_r_circ { RETURN rBody() + TARGET_ALT_KM*1000. }.

// desired plane normal (pragmatic)
FUNCTION desired_plane_normal {
  LOCAL inc IS DEG2RAD(TARGET_INC_DEG).
  LOCAL up IS NORMV(SHIP:POSITION:ORBIT).
  LOCAL east IS NORMV(SHIP:VELOCITY:SURFACE:VCRS(up)).
  RETURN NORMV( up*COS(inc) + (east:VCRS(up))*SIN(inc) ).
}.

// PVG direction
FUNCTION pvgDirection {
  PARAMETER nstar.
  LOCAL r IS SHIP:POSITION:ORBIT. LOCAL v IS SHIP:VELOCITY:ORBIT.
  LOCAL rhat IS NORMV(r). LOCAL vhat IS NORMV(v).
  LOCAL h IS r:VCRS(v). IF h:MAG=0 { RETURN vhat. }.
  LOCAL hhat IS NORMV(h).
  LOCAL termE   IS vhat.
  LOCAL termHmag IS NORMV( hhat:VCRS(r) ).
  LOCAL termHdir IS NORMV( r:VCRS( nstar:VCRS(hhat) ) ).
  LOCAL u_raw IS termE*W_EN + termHmag*W_HMAG + termHdir*W_HDIR.

  // atmo guard
  IF SHIP:ALTITUDE < 50000 {
    LOCAL aoa IS ARCCOS( CLAMP( NORMV(u_raw) * vhat , -1, 1) ).
    IF RAD2DEG(aoa) > MAX_AOA_DEG {
      LOCAL alpha IS CLAMP((RAD2DEG(aoa)-MAX_AOA_DEG)/RAD2DEG(aoa), 0, 0.8).
      SET u_raw TO NORMV(u_raw)*(1-alpha) + vhat*alpha.
    }.
  }.
  // slight vertical bias very low, if set
  IF SHIP:ALTITUDE < 10000 AND PITCH_LIMIT_ATMO > 0 {
    SET u_raw TO NORMV(u_raw*0.9 + rhat*0.1).
  }.
  RETURN NORMV(u_raw).
}.

// AP ETA governors
FUNCTION etaGovernor {
  PARAMETER minS, maxS.
  IF APOAPSIS <= SHIP:ALTITUDE { RETURN 1. }.
  IF ETA:APOAPSIS < minS { RETURN MAX(0.30, SHIP:THROTTLE - 0.01). }.
  IF ETA:APOAPSIS > maxS { RETURN MIN(1.00, SHIP:THROTTLE + 0.01). }.
  RETURN SHIP:THROTTLE.
}.

// ---------------------------------------------------------------------------
// NODE EXECUTOR (Kerbalism tolerant)
// ---------------------------------------------------------------------------
FUNCTION estimateBurnTime {
  PARAMETER dv.
  LOCAL a IS aggEngines().
  LOCAL thrust IS a:X. LOCAL isp IS a:Y. LOCAL mdot IS a:Z.
  IF thrust<=0 OR mdot<=0 { RETURN 0. }.
  LOCAL m0 IS SHIP:MASS.
  LOCAL mr IS EXP(-dv / (isp * CONSTANT:G0)). LOCAL m1 IS m0 * mr.
  LOCAL prop IS MAX(0, m0 - m1).
  RETURN prop / mdot.
}.

FUNCTION execNode {
  PARAMETER nodeRef.
  LOCAL dv0 IS nodeRef:DELTAV:MAG.
  LOCAL tB IS estimateBurnTime(dv0).
  LOCAL startUT IS nodeRef:TIME - tB/2.

  LOCK THROTTLE TO 0. SAS OFF.
  UNTIL TIME:SECONDS >= startUT { WAIT 0.1. }.

  // pre-burn ullage + ignite
  ullagePulse(ULLAGE_SEC). tryIgniteAll(). WAIT SPOOL_SEC.
  SET LAST_THRUST TO SHIP:AVAILABLETHRUSTAT(1.0).
  IF LAST_THRUST < 0.10 * SHIP:MASS * CONSTANT:G0 { STAGE. WAIT 0.4. }.

  LOCK STEERING TO nodeRef:DIR:FORE.
  LOCK THROTTLE TO 1.
  LOCAL retries IS REIGNITE_RETRIES.
  UNTIL nodeRef:DELTAV:MAG < CIRC_TOL_DV {
    maybeStage().
    IF SHIP:AVAILABLETHRUSTAT(1.0) < 0.05 * MAX(LAST_THRUST,1) AND retries > 0 {
      PRINT "Node stall: re-ignite.".
      ullagePulse(ULLAGE_SEC*0.6). tryIgniteAll(). WAIT SPOOL_SEC.
      SET retries TO retries - 1.
    }.
    IF nodeRef:DELTAV:MAG < 15 { LOCK THROTTLE TO 0.35. }.
    WAIT 0.
  }.
  LOCK THROTTLE TO 0. REMOVE nodeRef.
}.

// ---------------------------------------------------------------------------
// ASCENT PVG WITH CONTINUOUS CIRC ATTEMPT
// ---------------------------------------------------------------------------
FUNCTION ascentPVG {
  PARAMETER headingFromNorth.

  // Countdown & pad gate
  IF NOT countdownPVG(headingFromNorth) { RETURN FALSE. }.

  // Vertical off the pad
  LOCK STEERING TO HEADING(headingFromNorth, 90).
  LOCK THROTTLE TO 1.
  UNTIL SHIP:ALTITUDE > TURN_START_ALT { maybeStage(). WAIT 0. }.

  LOCAL nstar IS desired_plane_normal().
  LOCAL rTarget IS target_r_circ().
  LOCAL contSucceeded IS FALSE.

  // Phase 1: drive Ap to target radius using PVG + wide ETA band
  UNTIL APOAPSIS >= rTarget {
    LOCAL udir IS pvgDirection(nstar).
    LOCK STEERING TO LOOKDIRUP(udir, NORMV(SHIP:POSITION:ORBIT)).
    LOCK THROTTLE TO etaGovernor(ETAAP_MIN, ETAAP_MAX).
    maybeStage().
    WAIT 0.
  }.

  // Phase 2: try continuous circularization above CONT_SW_ALT
  IF CONT_CIRC_ENABLED AND SHIP:ALTITUDE >= CONT_SW_ALT {
    PRINT "Continuous circularization attempt...".
    UNTIL FALSE {
      // Keep AP slightly ahead; push Pe up while minimizing vertical rate at MECO
      LOCK THROTTLE TO etaGovernor(CONT_ETA_MIN, CONT_ETA_MAX).
      // steer near prograde for efficiency
      LOCK STEERING TO LOOKDIRUP(NORMV(SHIP:VELOCITY:ORBIT), NORMV(SHIP:POSITION:ORBIT)).

      maybeStage().

      // success criteria
      LOCAL peGoal IS rTarget - PE_GOAL_SLOP.
      IF SHIP:ORBIT:PERIAPSIS >= peGoal AND ABS(SHIP:VERTICALSPEED) <= VS_SLOP {
        LOCK THROTTLE TO 0.
        PRINT "Continuous circularization complete (MECO).".
        SET contSucceeded TO TRUE.
        BREAK.
      }.

      // abort criteria: TWR collapse / no thrust
      IF SHIP:AVAILABLETHRUSTAT(1.0) <= 0 {
        BREAK.
      }.
      WAIT 0.
    }.
  }.

  // If we didn’t complete on-the-fly, just MECO and let caller do a tiny cleanup node
  IF NOT contSucceeded { LOCK THROTTLE TO 0. }.

  RETURN TRUE.
}.

// Cleanup circularization at next AP (tiny if continuous succeeded)
FUNCTION circularizeToTarget {
  LOCAL rT IS target_r_circ().
  LOCAL o IS SHIP:ORBIT.
  LOCAL muv IS mu().
  LOCAL utAp IS o:APOAPSIS:TIME.
  IF utAp < TIME:SECONDS { SET utAp TO TIME:SECONDS + 5. }.
  LOCAL vNowA IS SQRT( muv * (2/o:APOAPSIS - 1/o:SEMIMAJORAXIS) ).
  LOCAL vCirc IS SQRT( muv / rT ).
  LOCAL dvPro IS vCirc - vNowA.
  IF ABS(dvPro) < CIRC_TOL_DV {
    PRINT "No cleanup burn needed.".
    RETURN.
  }.
  LOCAL n IS NODE(utAp, dvPro, 0, 0). ADD n.
  execNode(n).
}.

// ---------------------------------------------------------------------------
// UI / INPUT
// ---------------------------------------------------------------------------
FUNCTION getch { PARAMETER prompt, def.
  PRINT prompt + "[" + def + "]".
  LOCAL s IS "". SET s TO TERMINAL:INPUT:GETLINE().
  IF s = "" { RETURN def. } ELSE { RETURN s. }.
}.

FUNCTION queryTargets {
  IF USE_CONTRACT_INPUT {
    LOCAL altStr IS "" + TARGET_ALT_KM.
    LOCAL incStr IS "" + TARGET_INC_DEG.
    SET altStr TO getch("Target Circular Altitude (km): ", altStr).
    SET incStr TO getch("Target Inclination (deg): ", incStr).
    SET TARGET_ALT_KM TO altStr:TONUMBER.
    SET TARGET_INC_DEG TO incStr:TONUMBER.
  }.
}.

// Launch azimuth from latitude/inc (prograde). sin(az) = cos(inc)/cos(lat)
FUNCTION launchAzimuthFromInc {
  LOCAL lat IS SHIP:GEOPOSITION:LAT.
  LOCAL inc IS DEG2RAD(TARGET_INC_DEG).
  LOCAL s IS COS(inc) / MAX(0.0001, COS(DEG2RAD(lat))).
  SET s TO CLAMP(s, -1, 1).
  RETURN RAD2DEG(ARCSIN(s)). // from north (east ~90)
}.

// ---------------------------------------------------------------------------
// ENTRY
// ---------------------------------------------------------------------------
CLEARSCREEN.
queryTargets().

LOCAL az IS launchAzimuthFromInc().
PRINT "Launch azimuth from north: " + ROUND(az,1) + "°".

IF NOT ascentPVG(az) {
  PRINT "Ascent aborted on pad.".
  EXIT.
}.

// If continuous burn didn’t close perfectly, do a minimal cleanup
circularizeToTarget().

PRINT "PVG launch complete. Orbit: Ap " + ROUND(SHIP:ORBIT:APOAPSIS/1000,1) + " km, Pe " + ROUND(SHIP:ORBIT:PERIAPSIS/1000,1) + " km, Inc " + ROUND(SHIP:ORBIT:INCLINATION,2) + "°.".
