// Author: Atonsis
// kOS script (contracts only): plane-aligned launch → parking → bi-impulse Hohmann → final matching
// Features: Kerbalism-tolerant burns (re-ignite, auto-stage), ω solver, 30s countdown with T-20 gimbal check,
// and HARD THRUST GATE with safe abort shutdown (no action group trigger).

// ─────────────────────────────────────────────────────────────────────────────
// Math utils
// ─────────────────────────────────────────────────────────────────────────────
FUNCTION DEG2RAD { PARAMETER d. RETURN d * CONSTANT:DEGTORAD. }.
FUNCTION RAD2DEG { PARAMETER r. RETURN r * CONSTANT:RADTODEG. }.
FUNCTION CLAMP    { PARAMETER x, a, b. IF x < a { RETURN a. } IF x > b { RETURN b. } RETURN x. }.
FUNCTION WRAP360  { PARAMETER a. LOCAL r IS a - FLOOR(a/360)*360. IF r < 0 { SET r TO r + 360. } RETURN r. }.
FUNCTION ANGDIFF  { PARAMETER a,b. LOCAL d IS WRAP360(a) - WRAP360(b). IF d >= 180 { SET d TO d - 360. } IF d < -180 { SET d TO d + 360. } RETURN d. }.

// ─────────────────────────────────────────────────────────────────────────────
// Terminal input + parsing
// ─────────────────────────────────────────────────────────────────────────────
FUNCTION get_input {
    PARAMETER preface IS "input: ", line IS 0.
    LOCAL str IS "".
    PRINT (preface + str):PADRIGHT(TERMINAL:WIDTH) AT(0,line).
    UNTIL FALSE {
        IF TERMINAL:INPUT:HASCHAR {
            LOCAL c IS TERMINAL:INPUT:GETCHAR().
            IF c = TERMINAL:INPUT:ENTER { RETURN str. }.
            IF str:LENGTH + preface:LENGTH >= TERMINAL:WIDTH { PRINT CHAR(7). RETURN str. }.
            SET str TO str + c.
            PRINT (preface + str):PADRIGHT(TERMINAL:WIDTH) AT(0,line).
        }.
        WAIT 0.
    }.
}.
FUNCTION TO_NUM { PARAMETER s IS "". RETURN s:TONUMBER. }.

// ─────────────────────────────────────────────────────────────────────────────
// Environment + vehicle helpers
// ─────────────────────────────────────────────────────────────────────────────
FUNCTION computeTWR { RETURN SHIP:AVAILABLETHRUSTAT(1.0) / (SHIP:MASS * CONSTANT:G0). }.
lock bodyMu to body:mu.
lock bodyR to body:radius.
lock rotAng to body:rotationangle.
lock surfPos to ship:geopostition.

// Aggregate engine stats at full throttle; returns (thrustN, Isp, mdot)
FUNCTION enginesAggregate {
    LIST ENGINES IN el.
    LOCAL thrust IS 0.
    LOCAL wIsp   IS 0.
    FOR e IN el {
        IF e:THRUSTLIMIT > 0 {
            SET thrust TO thrust + e:MAXTHRUST.
            SET wIsp   TO wIsp + (e:ISP * e:MAXTHRUST).
        }.
    }.
    IF thrust <= 0 { RETURN V(0, 300, 0). }.
    LOCAL isp IS wIsp / thrust.
    LOCAL mdot IS thrust / (isp * CONSTANT:G0).
    RETURN V(thrust, isp, mdot).
}.

// Try to (re)ignite engines (helps with Kerbalism early shutdowns)
FUNCTION tryIgnition {
    LIST ENGINES IN el.
    FOR e IN el {
        IF e:THRUST = 0 OR e:FLAMEOUT {
            e:SHUTDOWN().
            WAIT 0.1.
            e:ACTIVATE().
        }.
    }.
    WAIT 0.2.
}.

// Auto-staging during any burn when thrust collapses
GLOBAL LAST_THRUST IS 0.
FUNCTION maybeStage {
    PARAMETER thrustFloorFrac IS 0.25.
    LOCAL cur IS SHIP:AVAILABLETHRUSTAT(1.0).
    IF cur > 0 { SET LAST_THRUST TO MAX(LAST_THRUST, cur). }.
    IF cur < thrustFloorFrac * MAX(LAST_THRUST, 1) {
        PRINT "Staging..." AT(0,7).
        STAGE.
        WAIT 0.5.
        SET LAST_THRUST TO SHIP:AVAILABLETHRUSTAT(1.0).
    }.
}.

// Launch heading from desired inclination & site latitude; retro flips westward solution
FUNCTION launchHeading {
    PARAMETER lat_deg, inc_deg, retro IS FALSE.
    LOCAL lat IS DEG2RAD(lat_deg).
    LOCAL inc IS DEG2RAD(inc_deg).
    IF ABS(inc_deg) < ABS(lat_deg) { PRINT "Note: inc < |lat|; expect small plane change.". }.
    LOCAL s IS COS(inc) / MAX(0.0001, COS(lat)).
    SET s TO CLAMP(s, -1, 1).
    LOCAL head IS RAD2DEG(ARCSIN(s)).
    IF retro { SET head TO 360 - head. }.
    RETURN head.
}.

// crude local sidereal angle ≈ rotation angle + longitude
FUNCTION localSidereal { PARAMETER siteLon. RETURN WRAP360(rotAng() + siteLon). }.

// Wait for launch window: LSA ≈ target LAN or LAN+180
FUNCTION waitForPlane {
    PARAMETER targetLAN_deg, tol_deg IS 2.
    LOCAL lon IS surfPos():LNG.
    PRINT "Waiting for plane window to LAN " + ROUND(targetLAN_deg,1) + "° (±" + tol_deg + "°)".
    UNTIL ABS(ANGDIFF(localSidereal(lon), targetLAN_deg)) < tol_deg OR ABS(ANGDIFF(localSidereal(lon), targetLAN_deg+180)) < tol_deg {
        PRINT "LSA " + ROUND(localSidereal(lon),1) + "°, Δ " + ROUND(ANGDIFF(localSidereal(lon), targetLAN_deg),1) + "°" AT(0,2).
        WAIT 1.
    }.
    PRINT "Plane window open.".
}.

// ─────────────────────────────────────────────────────────────────────────────
// SAFING ABORT used by thrust gate (no action group trigger)
// ─────────────────────────────────────────────────────────────────────────────
FUNCTION abortShutdown {
    PRINT "ABORT: Shutting down due to failed thrust gate.".
    // 1) Cut throttle immediately
    LOCK THROTTLE TO 0.
    // 2) Stage lock to prevent accidental staging during the hold
    STAGELOCK TRUE.
    // 3) Shut down all engines
    LIST ENGINES IN el.
    FOR e IN el { e:SHUTDOWN(). }.
    // 4) Vehicle safing
    SAS ON.
    RCS OFF.
    // NOTE: Abort action group intentionally NOT triggered (reserved for crewed missions).
    PRINT "Vehicle SAFE: throttle=0, engines SHUTDOWN, STAGELOCK=TRUE, SAS=ON, RCS=OFF.".
}.

// ─────────────────────────────────────────────────────────────────────────────
// Node planning & execution (bi-impulse, Kerbalism-tolerant executor)
// ─────────────────────────────────────────────────────────────────────────────
FUNCTION planNodeAtUT { PARAMETER ut, dvPro IS 0, dvNorm IS 0, dvRad IS 0. LOCAL n IS NODE(ut, dvPro, dvNorm, dvRad). ADD n. RETURN n. }.

// Tsiolkovsky-based burn-time estimate
FUNCTION estimateBurnTime {
    PARAMETER dv.
    LOCAL agg IS enginesAggregate().
    LOCAL thrust IS agg:X.
    LOCAL isp    IS agg:Y.
    LOCAL mdot   IS agg:Z.
    IF thrust <= 0 OR mdot <= 0 { RETURN 0. }.
    LOCAL m0 IS SHIP:MASS.
    LOCAL mr IS EXP(-dv / (isp * CONSTANT:G0)).
    LOCAL m1 IS m0 * mr.
    LOCAL prop IS MAX(0, m0 - m1).
    RETURN prop / mdot.
}.

// Resilient node burn with re-ignite, auto-staging, and rolling re-estimate
FUNCTION burnNode {
    PARAMETER n, leadFrac IS 0.5.
    LOCAL dv0 IS n:DELTAV:MAG.
    LOCAL Tburn IS estimateBurnTime(dv0).
    IF Tburn <= 0 { PRINT "Zero burn-time estimate; removing node.". REMOVE n. RETURN. }.
    LOCAL startUT IS n:TIME - (Tburn * leadFrac).

    SET SHIP:CONTROL:SAS TO OFF.
    LOCK THROTTLE TO 0.
    UNTIL TIME:SECONDS >= startUT {
        PRINT "Node in " + ROUND(n:TIME - TIME:SECONDS,1) + "s; start in " + ROUND(startUT - TIME:SECONDS,1) + "s      " AT(0,3).
        WAIT 0.2.
    }.

    LOCK STEERING TO n:DIR:FORE.
    WAIT 0.1.
    LOCK THROTTLE TO 1.
    SET LAST_THRUST TO SHIP:AVAILABLETHRUSTAT(1.0).

    LOCAL lastDV IS n:DELTAV:MAG.
    LOCAL stallTimer IS 0.

    UNTIL n:DELTAV:MAG < 1 {
        maybeStage().
        IF SHIP:AVAILABLETHRUSTAT(1.0) < 0.05 * MAX(LAST_THRUST,1) {
            SET stallTimer TO stallTimer + TIME:DELTAT.
            IF stallTimer > 0.6 {
                PRINT "Thrust stall detected, attempting engine re-ignite." AT(0,8).
                tryIgnition().
                SET stallTimer TO 0.
            }.
        } ELSE { SET stallTimer TO 0. }.
        IF n:DELTAV:MAG < 15 { LOCK THROTTLE TO 0.3. }.
        PRINT "dV left " + ROUND(n:DELTAV:MAG,1) + " m/s           " AT(0,4).
        WAIT 0.
    }.
    LOCK THROTTLE TO 0.
    REMOVE n.
}.

// Hohmann planner: circular→circular OR circular→elliptical (two impulses)
FUNCTION hohmannToTarget {
    PARAMETER targetAp_m, targetPe_m.
    LOCAL mu IS bodyMu().
    LOCAL o  IS SHIP:ORBIT.

    LOCAL r1 IS o:RADIUS.
    IF ABS(o:APOAPSIS - o:PERIAPSIS) > 200 { SET r1 TO o:PERIAPSIS. }.

    IF ABS(targetAp_m - targetPe_m) < 5 {
        LOCAL r2 IS targetAp_m.
        LOCAL v1      IS SQRT(mu / r1).
        LOCAL vTransP IS SQRT( 2*mu*r2 / (r1*(r1 + r2)) ).
        LOCAL dv1     IS vTransP - v1.
        LOCAL utPe    IS o:PERIAPSIS:TIME.
        IF utPe < TIME:SECONDS { SET utPe TO TIME:SECONDS + 5. }.
        LOCAL n1 IS planNodeAtUT(utPe, dv1, 0, 0).
        burnNode(n1).

        SET o TO SHIP:ORBIT.
        LOCAL utAp    IS o:APOAPSIS:TIME.
        IF utAp < TIME:SECONDS { SET utAp TO TIME:SECONDS + 10. }.
        LOCAL vTransA IS SQRT( 2*mu*r1 / (r2*(r1 + r2)) ).
        LOCAL v2      IS SQRT(mu / r2).
        LOCAL dv2     IS v2 - vTransA.
        LOCAL n2 IS planNodeAtUT(utAp, dv2, 0, 0).
        burnNode(n2).
        RETURN.
    }.

    // Elliptical target
    LOCAL vCircP  IS SQRT(mu / r1).
    LOCAL vTransP IS SQRT( 2*mu*targetAp_m / (r1*(r1 + targetAp_m)) ).
    LOCAL dv1     IS vTransP - vCircP.
    LOCAL utPe2   IS o:PERIAPSIS:TIME.
    IF utPe2 < TIME:SECONDS { SET utPe2 TO TIME:SECONDS + 5. }.
    LOCAL n1e IS planNodeAtUT(utPe2, dv1, 0, 0).
    burnNode(n1e).

    SET o TO SHIP:ORBIT.
    LOCAL utAp2  IS o:APOAPSIS:TIME.
    IF utAp2 < TIME:SECONDS { SET utAp2 TO TIME:SECONDS + 10. }.
    LOCAL rA     IS targetAp_m.
    LOCAL rP     IS targetPe_m.
    LOCAL aTgt   IS 0.5 * (rA + rP).
    LOCAL vNowA  IS SQRT( mu * ( 2/rA - 1/o:SEMIMAJORAXIS ) ).
    LOCAL vNewA  IS SQRT( mu * ( 2/rA - 1/aTgt ) ).
    LOCAL dv2e   IS vNewA - vNowA.
    LOCAL n2e IS planNodeAtUT(utAp2, dv2e, 0, 0).
    burnNode(n2e).
}.

// Plane alignment, ω solver, and tidy
FUNCTION planeAlignTo {
    PARAMETER inc_deg, LAN_deg.
    LOCAL o IS SHIP:ORBIT.
    LOCAL utAN IS o:LAN:TIME.
    IF utAN = 0 { SET utAN TO TIME:SECONDS + 30. }.
    LOCAL utDN IS utAN + o:PERIOD/2.
    LOCAL burnUT IS (utAN < utDN) ? utAN : utDN.
    LOCAL incNow IS o:INCLINATION.
    LOCAL dInc   IS ANGDIFF(inc_deg, incNow).
    IF ABS(dInc) < 0.2 { RETURN. }.
    LOCAL vAtNode IS o:VELOCITYAT(burnUT):ORBIT:MAG.
    LOCAL dvNorm  IS 2 * vAtNode * SIN(DEG2RAD(ABS(dInc)/2)).
    IF burnUT = utDN { SET dvNorm TO -dvNorm. }.
    LOCAL n IS planNodeAtUT(burnUT, 0, dvNorm, 0).
    burnNode(n).
}.

FUNCTION solveOmega {
    PARAMETER targetArg_deg, tol_deg IS 0.5, maxIters IS 6.
    LOCAL iter IS 0.
    UNTIL iter >= maxIters {
        SET iter TO iter + 1.
        LOCAL o IS SHIP:ORBIT.
        LOCAL dArg   IS ANGDIFF(targetArg_deg, o:ARGOFPE).
        IF ABS(dArg) <= tol_deg { BREAK. }.
        LOCAL utAp IS o:APOAPSIS:TIME.
        IF utAp < TIME:SECONDS { SET utAp TO TIME:SECONDS + 10. }.
        LOCAL dvRad IS CLAMP(dArg * 0.04, -6, 6).
        LOCAL n IS planNodeAtUT(utAp, 0, 0, dvRad).
        burnNode(n).
        WAIT 0.4.
    }.
}.

FUNCTION finalTidy {
    PARAMETER targetAp_m, targetPe_m, targetInc_deg, targetLAN_deg, targetArg_deg.
    LOCAL tolAlt IS 30.
    LOCAL tolAng IS 0.4.
    IF ABS(SHIP:ORBIT:INCLINATION - targetInc_deg) > tolAng { planeAlignTo(targetInc_deg, targetLAN_deg). }.
    IF ABS(SHIP:ORBIT:APOAPSIS - targetAp_m) > tolAlt OR ABS(SHIP:ORBIT:PERIAPSIS - targetPe_m) > tolAlt {
        LOCAL o IS SHIP:ORBIT.
        LOCAL mu IS bodyMu().
        LOCAL utPe IS o:PERIAPSIS:TIME.
        IF utPe < TIME:SECONDS { SET utPe TO TIME:SECONDS + 5. }.
        LOCAL rPe IS o:PERIAPSIS.
        LOCAL aT1 IS 0.5*(rPe + targetAp_m).
        LOCAL vNowP IS SQRT(mu*(2/rPe - 1/o:SEMIMAJORAXIS)).
        LOCAL vNewP IS SQRT(mu*(2/rPe - 1/aT1)).
        LOCAL n1 IS planNodeAtUT(utPe, vNewP - vNowP, 0, 0).
        burnNode(n1).
        SET o TO SHIP:ORBIT.
        LOCAL utAp IS o:APOAPSIS:TIME.
        IF utAp < TIME:SECONDS { SET utAp TO TIME:SECONDS + 10. }.
        LOCAL rAp IS o:APOAPSIS.
        LOCAL aT2 IS 0.5*(rAp + targetPe_m).
        LOCAL vNowA IS SQRT(mu*(2/rAp - 1/o:SEMIMAJORAXIS)).
        LOCAL vNewA IS SQRT(mu*(2/rAp - 1/aT2)).
        LOCAL n2 IS planNodeAtUT(utAp, vNewA - vNowA, 0, 0).
        burnNode(n2).
    }.
    IF ABS(ANGDIFF(SHIP:ORBIT:ARGOFPE, targetArg_deg)) > tolAng { solveOmega(targetArg_deg, tolAng, 4). }.
    PRINT "Final → Ap " + ROUND(SHIP:ORBIT:APOAPSIS,0) + " m, Pe " + ROUND(SHIP:ORBIT:PERIAPSIS,0) + " m, Inc " + ROUND(SHIP:ORBIT:INCLINATION,2) + "°, LAN " + ROUND(SHIP:ORBIT:LAN,2) + "°, Arg " + ROUND(SHIP:ORBIT:ARGOFPE,2) + "°.".
}.

// ─────────────────────────────────────────────────────────────────────────────
// Ascent with gravity turn (liftoff triggered by countdown30())
// ─────────────────────────────────────────────────────────────────────────────
FUNCTION gravityTurn {
    PARAMETER head_deg, pit0 IS 90, pitEnd IS 10, turnStartAlt IS 1000, turnEndAlt IS 45000, targAp_m IS 180000.
    LOCK STEERING TO HEADING(head_deg, pit0).
    LOCK THROTTLE TO 1.
    UNTIL SHIP:ALTITUDE > turnStartAlt { maybeStage(). WAIT 0. }.
    UNTIL APOAPSIS > targAp_m {
        LOCAL a IS CLAMP((SHIP:ALTITUDE - turnStartAlt) / (turnEndAlt - turnStartAlt), 0, 1).
        LOCAL pit IS pit0 + (pitEnd - pit0)*a.
        LOCK STEERING TO HEADING(head_deg, pit).
        IF APOAPSIS > SHIP:ALTITUDE {
            IF ETA:APOAPSIS < 45 { LOCK THROTTLE TO MAX(0.4, SHIP:THROTTLE - 0.01). }.
            IF ETA:APOAPSIS > 65 { LOCK THROTTLE TO MIN(1,    SHIP:THROTTLE + 0.01). }.
        }.
        maybeStage().
        PRINT "AP " + ROUND(APOAPSIS/1000,1) + " km  ETA " + ROUND(ETA:APOAPSIS,1) + "s  Pitch " + ROUND(pit,1) + "°   " AT(0,6).
        WAIT 0.
    }.
    LOCK THROTTLE TO 0.
    PRINT "MECO. Coast to AP for park circ.".
}.

// ─────────────────────────────────────────────────────────────────────────────
// Countdown (30s) with engine gimbal check at T-20 and HARD thrust gate
// ─────────────────────────────────────────────────────────────────────────────
FUNCTION gimbalCheck {
    PRINT "T-20s: Engine gimbal check.".
    LIST ENGINES IN el.
    FOR e IN el {
        PRINT "  " + e:TAG + " gimbal? " + e:HASGIMBAL + ( e:HASGIMBAL ? (" range " + ROUND(e:GIMBALRANGE,1) + "°") : "" ).
    }.
    LOCAL head IS HEADING(90, 90).
    LOCK STEERING TO head.
    WAIT 0.2.
    LOCK STEERING TO HEADING(90, 88).
    WAIT 0.7.
    LOCK STEERING TO HEADING(90, 92).
    WAIT 0.7.
    LOCK STEERING TO head.
    PRINT "Gimbal exercise complete.".
}.

FUNCTION countdown30 {
    PARAMETER liftoffHeading IS 90.
    SAS OFF. RCS ON.
    LOCK THROTTLE TO 0.
    CLEARSCREEN.
    PRINT "Entering Terminal Count (T-00:30)".

    FROM { LOCAL t IS 30. } UNTIL t = 0 STEP { SET t TO t - 1. } DO {
        IF t = 20 { gimbalCheck(). }.
        IF t = 10 { PRINT "T-10: Final checks...". }.
        IF t = 5  { PRINT "T-5: Engine start sequence...". LOCK THROTTLE TO 0.4. }.
        IF t = 3  { LOCK THROTTLE TO 1. }.
        PRINT "T-00:" + (t < 10 ? "0" + t : t).
        WAIT 1.
    }.

    // Attempt ignition
    tryIgnition().
    WAIT 0.5.

    // HARD thrust gate: require >= 25% of weight in thrust before committing
    SET LAST_THRUST TO SHIP:AVAILABLETHRUSTAT(1.0).
    IF LAST_THRUST < 0.25 * SHIP:MASS * CONSTANT:G0 {
        PRINT "Thrust gate FAIL at ignition. Aborting launch.".
        abortShutdown().
        RETURN FALSE.
    }.

    // Commit to liftoff
    STAGELOCK FALSE.
    LOCK STEERING TO HEADING(liftoffHeading, 90).
    STAGE.
    PRINT "Liftoff.".
    RETURN TRUE.
}.

// ─────────────────────────────────────────────────────────────────────────────
// Mode helpers: retrograde & sun-synchronous
// ─────────────────────────────────────────────────────────────────────────────
FUNCTION resolveMode {
    IF NOT EXISTS GLOBAL ORBIT_MODE { SET ORBIT_MODE TO "prograde". }. // ORBIT_MODE ∈ {"prograde","retrograde","sunsync"}
    IF ORBIT_MODE = "retrograde" { SET GLOBAL IS_RETRO TO TRUE. RETURN. }.
    IF ORBIT_MODE = "sunsync" {
        LOCAL b IS SHIP:BODY:NAME.
        IF b = "Kerbin" { SET TARGET_INC TO 97.4. } ELSE { SET TARGET_INC TO 98.7. }.
        SET GLOBAL IS_RETRO TO TRUE.
        RETURN.
    }.
    SET GLOBAL IS_RETRO TO FALSE.
}.

// ─────────────────────────────────────────────────────────────────────────────
// Contract path ONLY
// ─────────────────────────────────────────────────────────────────────────────
FUNCTION contractQuery {
    PRINT "Enter the contract parameters: ".
    PRINT " ".
    LOCAL targetApStr   IS get_input("Final Desired Apoapsis (m): ").
    LOCAL targetPeStr   IS get_input("Final Desired Periapsis (m): ").
    LOCAL targetIncStr  IS get_input("Final Desired Inclination (deg): ").
    LOCAL targetLANStr  IS get_input("Final Desired LAN (deg): ").
    LOCAL targetArgStr  IS get_input("Final Desired Arg of Pe (deg): ").
    LOCAL parkAltStr    IS get_input("Desired Parking Orbit Altitude (km): ").
    LOCAL modeStr       IS get_input("Orbit mode [prograde/retrograde/sunsync]: ").

    GLOBAL TARGET_AP   IS TO_NUM(targetApStr).
    GLOBAL TARGET_PE   IS TO_NUM(targetPeStr).
    GLOBAL TARGET_INC  IS TO_NUM(targetIncStr).
    GLOBAL TARGET_LAN  IS WRAP360(TO_NUM(targetLANStr)).
    GLOBAL TARGET_ARG  IS WRAP360(TO_NUM(targetArgStr)).
    GLOBAL PARK_ALT_KM IS TO_NUM(parkAltStr).
    GLOBAL ORBIT_MODE  IS modeStr:LOWER.

    resolveMode().

    PRINT "Targets set. Ap " + TARGET_AP/1000 + " km, Pe " + TARGET_PE/1000 + " km, Inc " + TARGET_INC + "°, LAN " + TARGET_LAN + "°, Arg " + TARGET_ARG + "°, Park " + PARK_ALT_KM + " km, Mode " + ORBIT_MODE + ".".

    contractLaunch().
}.

FUNCTION contractLaunch {
    // 1) Wait for plane (LAN) window
    waitForPlane(TARGET_LAN, 2).

    // 2) Compute heading
    LOCAL myLat IS surfPos():LAT.
    LOCAL head IS launchHeading(myLat, TARGET_INC, IS_RETRO).
    PRINT "Launch heading: " + ROUND(head,1) + "° (retro=" + IS_RETRO + ")".

    // 3) 30s countdown → liftoff gate
    IF NOT countdown30(head) { PRINT "Launch aborted before liftoff."; RETURN. }.

    // 4) Ascent to slightly above parking AP
    LOCAL targApAscent IS (bodyR() + PARK_ALT_KM*1000) + 20000.
    gravityTurn(head, 90, 10, 1000, 45000, targApAscent).

    // 5) Parking circularization to PARK_ALT_KM
    LOCAL o IS SHIP:ORBIT.
    LOCAL mu IS bodyMu().
    LOCAL tgtR IS bodyR() + PARK_ALT_KM*1000.
    LOCAL utApCirc IS o:APOAPSIS:TIME.
    IF utApCirc < TIME:SECONDS { SET utApCirc TO TIME:SECONDS + 5. }.
    LOCAL vNow IS SQRT(mu*(2/o:APOAPSIS - 1/o:SEMIMAJORAXIS)).
    LOCAL vCirc IS SQRT(mu / tgtR).
    LOCAL nCirc IS planNodeAtUT(utApCirc, vCirc - vNow, 0, 0).
    burnNode(nCirc).

    // 6) Plane cleanup (inc/LAN)
    planeAlignTo(TARGET_INC, TARGET_LAN).

    // 7) Bi-impulse Hohmann to target Ap/Pe
    hohmannToTarget(TARGET_AP, TARGET_PE).

    // 8) ω solver + final tidy
    solveOmega(TARGET_ARG, 0.5, 6).
    finalTidy(TARGET_AP, TARGET_PE, TARGET_INC, TARGET_LAN, TARGET_ARG).

    PRINT "Contract profile complete.".
}.

// ─────────────────────────────────────────────────────────────────────────────
// Entry (contracts only)
// ─────────────────────────────────────────────────────────────────────────────
CLEARSCREEN.
contractQuery().
