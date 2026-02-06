// ============================================================================
// PROBE Moon Lander — RSS/RO/RP-1
// Powered Descent Guidance + Autostage + Ullage/Spool + Kerbalism retries
// Author: Atonsis
// ============================================================================

// ---------- CONFIG ----------
GLOBAL TGT_LAT IS 0.0.         // deg (+N)
GLOBAL TGT_LON IS 0.0.         // deg (+E)
GLOBAL ASK_TARGET IS TRUE.     // prompt at start

// Deorbit planning
GLOBAL DEORBIT_PE_M     IS 12000. // target perilune above terrain (m)
GLOBAL DEORBIT_LEAD_KM  IS 40.    // start deorbit this many km before target groundtrack

// Guidance gains (lateral = position+velocity; vertical = v(h) schedule)
GLOBAL K_PH   IS 0.015.       // [1/s] position-to-velocity gain (lateral)
GLOBAL K_DH   IS 0.60.        // [–]    damping vs lateral velocity
GLOBAL K_V0   IS 1.80.        // vertical v_ref = -K_V0 * sqrt(h) (m/s)
GLOBAL K_VF   IS 0.8.         // extra damping vs vertical speed near ground

GLOBAL TAU_A  IS 2.0.         // seconds — accel “time constant” for a_cmd = (v_des-v)/tau + g
GLOBAL TOUCH_VD_MAX IS 0.8.   // m/s vertical target at touchdown
GLOBAL TOUCH_VH_MAX IS 0.6.   // m/s horizontal target at touchdown

// Engine ops / fault tolerance
GLOBAL ULLAGE_SEC IS 1.0.
GLOBAL SPOOL_SEC  IS 0.8.
GLOBAL REIGNITE_RETRIES IS 2.
GLOBAL THRUST_FLOOR_FRAC IS 0.22.

// ---------- MATH ----------
FUNCTION NORMV { PARAMETER v. IF v:MAG=0 {RETURN V(0,0,0).} RETURN v/v:MAG. }.
FUNCTION CLAMP { PARAMETER x,a,b. IF x<a {RETURN a.} IF x>b {RETURN b.} RETURN x. }.
FUNCTION DEG2RAD { PARAMETER d. RETURN d*CONSTANT:DEGTORAD. }.
FUNCTION RAD2DEG { PARAMETER r. RETURN r*CONSTANT:RADTODEG. }.

// ---------- ENV HELPERS ----------
FUNCTION MU    { RETURN SHIP:BODY:MU. }.
FUNCTION RBODY { RETURN SHIP:BODY:RADIUS. }.

FUNCTION RADARALT {
  // Terrain-relative altitude if available, else fallback to sea-level
  LOCAL gp IS SHIP:GEOPOSITION.
  IF gp:HASTERRAINHEIGHT { RETURN MAX(0, SHIP:ALTITUDE - gp:TERRAINHEIGHT). }
  ELSE { RETURN SHIP:ALTITUDE. }.
}.

FUNCTION AGG_ENG {
  LIST ENGINES IN el.
  LOCAL thrust IS 0. LOCAL wisp IS 0.
  FOR e IN el { IF e:THRUSTLIMIT>0 { SET thrust TO thrust+e:MAXTHRUST. SET wisp TO wisp + e:MAXTHRUST*e:ISP. } }.
  IF thrust<=0 { RETURN V(0,300,0). }.
  LOCAL isp IS wisp/thrust.
  LOCAL mdot IS thrust/(isp*CONSTANT:G0).
  RETURN V(thrust, isp, mdot).
}.

GLOBAL LAST_THRUST IS 0.
FUNCTION AUTOSTAGE {
  PARAMETER frac IS THRUST_FLOOR_FRAC.
  LOCAL cur IS SHIP:AVAILABLETHRUSTAT(1.0).
  IF cur>0 { SET LAST_THRUST TO MAX(LAST_THRUST,cur). }.
  IF cur < frac*MAX(LAST_THRUST,1) {
    PRINT "Auto-stage..." AT(0,2).
    STAGE. WAIT 0.5.
    SET LAST_THRUST TO SHIP:AVAILABLETHRUSTAT(1.0).
  }.
}.

FUNCTION ULLAGE {
  PARAMETER secs IS ULLAGE_SEC.
  RCS ON.
  IF SHIP:CONTROL:HASFIELDS("FORE") {
    SET SHIP:CONTROL:FORE TO 1. WAIT secs. SET SHIP:CONTROL:FORE TO 0.
  } ELSE {
    SET SHIP:CONTROL:Z TO 1. WAIT secs. SET SHIP:CONTROL:Z TO 0.
  }.
}.

FUNCTION IGNITE_ALL {
  LIST ENGINES IN el.
  FOR e IN el { e:SHUTDOWN(). WAIT 0.05. e:ACTIVATE(). }.
}.

// ---------- UI ----------
FUNCTION GETCH { PARAMETER prompt, def.
  PRINT prompt + "[" + def + "]".
  LOCAL s IS "".
  SET s TO TERMINAL:INPUT:GETLINE().
  IF s="" { RETURN def. } ELSE { RETURN s. }.
}.

FUNCTION QUERY {
  IF ASK_TARGET {
    LOCAL latS IS ""+TGT_LAT.
    LOCAL lonS IS ""+TGT_LON.
    SET latS TO GETCH("Target Latitude (deg): ", latS).
    SET lonS TO GETCH("Target Longitude (deg +E): ", lonS).
    SET TGT_LAT TO latS:TONUMBER.
    SET TGT_LON TO lonS:TONUMBER.
  }.
}.

// ---------- GEOMETRY ----------
FUNCTION UPVEC { RETURN NORMV(SHIP:POSITION:ORBIT). }.
FUNCTION POS_SURF { RETURN SHIP:POSITION:SURFACE. }.
FUNCTION POS_TGT {
  LOCAL ll IS LATLNG(TGT_LAT, TGT_LON).
  RETURN ll:POSITION. // position from body center (world)
}.

FUNCTION HPLANE {
  // projection plane at ship location (tangent to surface)
  LOCAL up IS UPVEC().
  RETURN up.
}.

FUNCTION LATERAL_DELTAPOS {
  LOCAL up IS UPVEC().
  LOCAL d  IS POS_TGT() - SHIP:POSITION:ORBIT.
  RETURN d - (d·up)*up. // remove radial
}.

FUNCTION VEL_ORB { RETURN SHIP:VELOCITY:ORBIT. }.

// ---------- BURN PRIMITIVES ----------
FUNCTION THROTTLE_FOR_ACCEL {
  PARAMETER a_req.
  LOCAL agg IS AGG_ENG().
  LOCAL thrust IS agg:X.
  LOCAL m IS SHIP:MASS.
  LOCAL a_max IS (thrust / MAX(0.001, m)).
  RETURN CLAMP(a_req / MAX(0.001, a_max), 0, 1).
}.

// ---------- DEORBIT ----------
FUNCTION WAIT_UNTIL_OVERTRACK {
  // Wait until ground distance to target < DEORBIT_LEAD_KM, then deorbit
  UNTIL TRUE {
    LOCAL dvec IS LATERAL_DELTAPOS().
    LOCAL dist IS dvec:MAG.
    PRINT "Groundrange to target: " + ROUND(dist/1000,1) + " km        " AT(0,1).
    IF dist/1000 < DEORBIT_LEAD_KM { BREAK. }.
    WAIT 0.5.
  }.
}.

FUNCTION DEORBIT_BURN {
  // Plan a short retrograde to set perilune ~ DEORBIT_PE_M (above terrain)
  LOCAL o IS SHIP:ORBIT.
  LOCAL mu IS MU().
  LOCAL r  IS o:RADIUS.
  LOCAL v  IS SQRT(mu * (2/r - 1/o:SEMIMAJORAXIS)). // vis-viva
  // Desired new Pe radius:
  LOCAL peR IS RBODY() + MAX(2000, DEORBIT_PE_M).
  LOCAL aT  IS 0.5*(r + peR). // transfer ellipse with current r as Ap (roughly at overtrack)
  LOCAL vNew IS SQRT(mu * (2/r - 1/aT)).
  LOCAL dv  IS vNew - v. // retrograde (negative)
  // Burn immediately, retrograde
  LOCK STEERING TO SHIP:FACING:RETROGRADE.
  ULLAGE(). IGNITE_ALL(). WAIT SPOOL_SEC.
  SET LAST_THRUST TO SHIP:AVAILABLETHRUSTAT(1.0).
  LOCK THROTTLE TO 1.
  UNTIL (SHIP:VELOCITY:ORBIT:MAG - v) <= dv {
    AUTOSTAGE().
    WAIT 0.
  }.
  LOCK THROTTLE TO 0.
}.

// ---------- POWERED DESCENT GUIDANCE ----------
FUNCTION PDL_Guidance {
  // Run from high gate to touchdown.
  // Returns TRUE on success.
  SAS OFF.
  RCS ON.

  // ensure engines lit:
  IF SHIP:AVAILABLETHRUSTAT(1.0) <= 0 {
    ULLAGE(). IGNITE_ALL(). WAIT SPOOL_SEC.
  }.

  UNTIL FALSE {
    LOCAL rVec IS SHIP:POSITION:ORBIT.
    LOCAL up   IS NORMV(rVec).
    LOCAL v    IS VEL_ORB().
    LOCAL v_v  IS (v·up).         // vertical speed (m/s, +up)
    LOCAL v_hv IS v - v_v*up.     // horizontal velocity vector
    LOCAL v_h  IS v_hv:MAG.

    LOCAL gmag IS MU() / (rVec:MAG^2).
    LOCAL gvec IS -up * gmag.

    LOCAL hrad IS RADARALT().

    // desired lateral velocity: proportional to lateral displacement & damp existing v_h
    LOCAL dpos_h IS LATERAL_DELTAPOS().
    LOCAL v_des_h IS -K_PH * dpos_h - K_DH * v_hv.

    // desired vertical schedule (Apollo-like v(h) ~ -k*sqrt(h)), clamp near ground
    LOCAL vref_v IS -K_V0 * SQRT(MAX(hrad,0)) - K_VF * (MAX(0, -v_v)). // damp if descending too fast
    SET vref_v TO MAX(-50, vref_v). // cap sink rate
    IF hrad < 20 { SET vref_v TO -TOUCH_VD_MAX. } // flare

    LOCAL v_des_v IS up * vref_v.

    LOCAL v_des IS v_des_h + v_des_v.

    // acceleration command
    LOCAL a_cmd IS (v_des - v) / TAU_A + gvec.

    // steering & throttle
    LOCAL a_mag IS a_cmd:MAG.
    IF a_mag < 0.05 { SET a_mag TO 0.05. }.
    LOCAL dir   IS NORMV(a_cmd).
    LOCK STEERING TO LOOKDIRUP(dir, up).
    LOCK THROTTLE TO THROTTLE_FOR_ACCEL(a_mag).

    // housekeeping
    AUTOSTAGE().

    // Kerbalism stall handling
    IF SHIP:AVAILABLETHRUSTAT(1.0) < 0.05 * MAX(LAST_THRUST,1) {
      // try re-ignite a couple of times
      LOCAL tries IS REIGNITE_RETRIES.
      UNTIL SHIP:AVAILABLETHRUSTAT(1.0) > 0 OR tries = 0 {
        PRINT "Thrust stall, re-igniting..." AT(0,3).
        ULLAGE(ULLAGE_SEC*0.6). IGNITE_ALL(). WAIT SPOOL_SEC.
        SET tries TO tries - 1.
      }.
    }.

    // touchdown condition
    IF hrad < 0.6 AND ABS(v_v) < 0.8 AND v_h < 0.8 {
      LOCK THROTTLE TO 0.
      BREAK.
    }.

    WAIT 0.
  }.

  // Kill remaining motion with gentle taps if needed
  RCS ON.
  WAIT 0.3.
  PRINT "Touchdown.".
  RETURN TRUE.
}.

// ---------- ENTRY ----------
CLEARSCREEN.
QUERY().
PRINT "Target: " + ROUND(TGT_LAT,4) + "°, " + ROUND(TGT_LON,4) + "°".

// Deorbit when close to groundtrack, then PDL
WAIT_UNTIL_OVERTRACK().
DEORBIT_BURN().
PRINT "Coasting to low perilune...".
WAIT UNTIL RADARALT() < 30000. // enter descent sphere

// Light and descend
IF PDL_Guidance() {
  PRINT "Landed (probe).".
} ELSE {
  PRINT "Landing failed.".
}.
