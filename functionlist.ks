//Author: Atonsis

// *****************************************
//             GLOBAL FUNCTIONS
// *****************************************

//Captures input for parameters
// FUNCTION get_input {
//     PARAMETER preface IS "input: ", line IS 0.
//     LOCAL str IS "".
//     PRINT (preface + str):PADRIGHT(TERMINAL:WIDTH) AT(0,line).
//     UNTIL FALSE {
//         IF TERMINAL:INPUT:HASCHAR {
//             LOCAL inChar IS TERMINAL:INPUT:GETCHAR().
//             IF inChar = TERMINAL:INPUT:ENTER {
//                 RETURN str.
//             } ELSE {
//                 IF str:LENGTH + preface:LENGTH >= TERMINAL:WIDTH {
//                     PRINT CHAR(7).
//                     RETURN str.
//                 } ELSE {
//                     SET str TO str + inChar.
//                 }
//             }
//             PRINT (preface + str):PADRIGHT(TERMINAL:WIDTH) AT(0,line).
//         }
//         WAIT 0.
//     }
// }

GLOBAL function computeTWR {
  //--- total mass
  set totalMass to ship:mass.
  local stageClamp is 1.
  //--- total mass without the clamps mass
  for prt in ship:partsDubbed("clamps") {
    set totalMass to totalMass - prt:mass.
  }

  if ship:partsDubbed("clamps"):length > 0 {
    set stageClamp to ship:stagenum - ship:partsDubbed("clamps")[0]:stage.
  }

  //--- list of engines ignited before clamps
  list ENGINES in engList.
  local firstStageEngine is list().
  for eng in engList {
    if eng:stage >= ship:stagenum - stageClamp {firstStageEngine:add(eng).}
  }

  set wantedThrust to 0.
  for en in firstStageEngine {
    set wantedThrust to wantedThrust + en:Thrust.
  }

  //--- gravity
  set g_here to body:mu / ((body:radius + ship:altitude)^2).
  //--- TWR
  return wantedThrust / (totalMass*g_here).
}

GLOBAL function countdown {
    SAS off.
    RCS on. 
    wait 2.
    clearScreen.
    wait 2.
    print " ".
    print "Entering Terminal Count.".
    wait 1.
    print "T-00:15.".
    wait 5.
    print "T-00:10".
    wait 1.
    print "T-00:09".
    wait 1.
    print "T-00:08".
    wait 1.
    print "T-00:07".
    wait 1.
    print "T-00:06".
    wait 1.
    print "T-00:05".
    wait 1.
    print "T-00:04".
    wait 1.
    lock throttle to 1.
    print "Main Engine Start.".
    stage.
    wait 1.
    if (SHIP:AVAILABLETHRUSTAT(1.0) < 0.25 *MASS*CONSTANT:g0) {
        print " ".
        print "Subnominal Thrust Detected.".
        print "Attempting Shutdown.".
        lock throttle to 0.
        set abort to true.
        global mode to 0. 
    } else {
            set abort to false.
            wait .5.
            print "T-00:02".
            wait 1.
            print "T-00:01".
            wait 1.
            clearScreen.
     }
     main().
}

GLOBAL function liftoff {
    parameter deltaSec is 5.
    local startAlt is alt:radar.
 
    wait until TWR > 1.1.
    wait until stage:ready.

    until ship:partsDubbed("clamps"):length = 0 {
        stage.
        wait until stage:ready.
        wait 0.1.
    }
    print ("Liftoff!!").
    wait until alt:radar > 2 * startAlt.
    clearScreen.
}

GLOBAL function autoStage {
    PARAMETER enableStage IS TRUE.
    LOCAL needStage IS FALSE.
    IF enableStage AND STAGE:READY {
        IF MAXTHRUST = 0 {
            SET needStage TO TRUE.
        } ELSE {
            LOCAL engineList IS LIST().
            LIST ENGINES IN engineList.
            FOR engine IN engineList {
                IF engine:IGNITION AND engine:FLAMEOUT {
                    SET needStage TO TRUE.
                    BREAK.
                }
            }
        }
        IF needStage    {
            STAGE.
            STEERINGMANAGER:RESETPIDS().
            print " ".
            PRINT "Staged".
        }
    } ELSE {
        SET needStage TO TRUE.
    }
    RETURN needStage.
}

GLOBAL function gravityTurn {
    parameter targetAlt, targetInc, pitchAngle.
    parameter subobt is false.
    local directionTilt is heading(targetInc, pitchAngle).
    lock steering to directionTilt.
    print("Starting Gravity Turn.").
    wait until vAng(facing:vector,directionTilt:vector) < 1.
    wait until vAng(srfPrograde:vector, facing:vector) < 1.
    lock steering to heading(targetInc,90 - vAng(up:vector, srfPrograde:vector)).
    wait until ship:altitude >= transitionNavBall or apoapsis >= 0.9*targetAlt.
    lock steering to heading(targetInc,90 - vAng(up:vector, Prograde:vector)).
    if not subobt {
        startPIDcircularization(targetAlt).
        lock throttle to 0.
        if ship:altitude < ship:body:atm:height - 5000 {
            set warp to 1.
        }
        wait until ship:altitude > ship:body:atm:height - 5000.
        set warp to 0.
        set kUniverse:timeWarp:mode to "RAILS".
        wait until ship:altitude > ship:body:atm:height.
    }
    print("Gravity Turn ended.").
    set mode to 0.
}

GLOBAL function startPIDcircularization {
    parameter wantedApo.
    clearScreen.
    print("PID loop for circularization").
    set pitchPID to PIDLoop(1, 0.2, 0.5, -8, 3).
    set pitchPID:SETPOINT to wantedApo.
    until availableThrust <=0.1 or ship:orbit:eccentricity <= 0.0001 {
        set wanted_pitch to pitchPID:UPDATE(time:seconds, ship:orbit:apoapsis).
        lock steering to heading(90, wanted_pitch).
        wait 0.
    }
}

GLOBAL function kill {
    until mode > 0 {
        wait 1.
        print " ".
        print "Terminating Program.".
        wait 1. 
        break.
    }
}

GLOBAL function deorbit{
    lock throttle to 1.
    wait until periapsis < 20000.
    lock throttle to 0.
    wait 1.
    print "Deorbit Complete.".
    wait 5.
    print "Service/Deorbit Module Jettison.".
    stage.
}

GLOBAL function descent{
    clearscreen.
    print "Running Descent Program.".
    sas on.
    rcs on.
    wait 2.
    //Aligns with Retrograde vector
    print "Pointing Retrograde.".
    set sasmode to "retrograde".
    wait until vAng(ship:facing:vector, ship:retrograde:vector) < 0.5.
    //Seperates return vehicle
    wait until alt:ship < 80000.
    print "Service/Deorbit Module Jettison.".
    stage.
    //Drogue Chutes
    wait until alt:radar < 8000.
    print "Drogue Chutes Deployed".
    AG9.
    //Main Chutes
    wait until alt:radar < 3000.
    print "Drogues Cut. Main Chutes Deployed.".
    AG10.
    wait 2.
    //Program end
    sas off.
    rcs off.
    print "Descent Program Complete.".
}

GLOBAL function payloadDeploy{
   wait until alt:radar > 140000 and engine:FLAMEOUT.
   print "Deploying Payload.".
   stage.
}

GLOBAL function descentAbort{
   wait until VERTICALSPEED < 0 and alt:ship < 30000.
   print "FTS Activated.".
   abort. 
}

//***************************
// Maneuver execution script
//***************************

   // Executes next maneuver
GLOBAL FUNCTION mnv {
   IF HASNODE {
      CLEARSCREEN.
      SAS OFF.
         // amount of time before end to reduce burn
      SET startReduceTime to 2.
         // holds data regarding maneuver node
      SET mNode to NEXTNODE.
         // makes sure there are active engines
      IF (currentISP() < 0) {
         PRINT " ".
         PRINT "NO ACTIVE ENGINES.".
         WAIT UNTIL (currentISP() > 0).
      }
         // start time of burn
      SET startTime to calculateStartTime(mNode, startReduceTime).
         // start direction of burn
      SET startVector to mNode:BURNVECTOR.
      lockSteering(mNode).
      startBurn(startTime).
      WAIT UNTIL burnTime(mNode) < startReduceTime.
      reduceThrottle().
      endBurn(mNode, startVector).
         // if no node in path, program ends
   } ELSE {
      PRINT " ".
      PRINT "No node in flight path.".
      PRINT " ".
   }
}

   // calculates the start time of the burn
GLOBAL FUNCTION calculateStartTime {
   PARAMETER mNode.
   PARAMETER startReduceTime.
   RETURN TIME:SECONDS + mNode:ETA - halfBurnTime(mNode) - startReduceTime/2.
}

   // locks attitude to the burn vector
GLOBAL FUNCTION lockSteering {
   PARAMETER mNode.
   LOCK STEERING to mNode:BURNVECTOR.
   PRINT " ".
   PRINT "Locking attitude to burn vector.".
}

   // maneuver ends when burn vector deviates by more than 3.5 degrees
GLOBAL FUNCTION maneuverComplete {
   PARAMETER mNode.
   PARAMETER startVector.
   RETURN VANG(startVector, mNode:BURNVECTOR) > 3.5.
}

   // calculates how long the burn will take
GLOBAL FUNCTION burnTime {
   PARAMETER mNode.
   SET bTime to -1.
   SET delV to mNode:BURNVECTOR:MAG. 
   SET finalMass to MASS / (CONSTANT:E^(delV/(currentISP()*CONSTANT:g0))).
   //SET startAcc to AVAILABLETHRUST / MASS.
   //SET finalAcc to AVAILABLETHRUST / finalMass.
      // checking to make sure engines haven't flamed out
   IF (AVAILABLETHRUST > 0) {
      //SET bTime to 2*delV / (startAcc+finalAcc).
      SET bTime to delV*(MASS - finalMass) / AVAILABLETHRUST / LN(MASS/finalMass).
   } 
   RETURN bTime.        
}

   // calculates how long to do half the burn
GLOBAL FUNCTION halfBurnTime {
   PARAMETER mNode.
   SET bTime to -1.
   SET delV to mNode:BURNVECTOR:MAG/2. 
   SET finalMass to MASS / (CONSTANT:E^(delV/(currentISP()*CONSTANT:g0))).
   //SET startAcc to AVAILABLETHRUST / MASS.
   //SET finalAcc to AVAILABLETHRUST / finalMass.
      // checking to make sure engines haven't flamed out
   IF (AVAILABLETHRUST > 0) {
      //SET bTime to 2*delV / (startAcc+finalAcc).
      SET bTime to delV*(MASS - finalMass) / AVAILABLETHRUST / LN(MASS/finalMass).
   } 
   RETURN bTime.        
}

   // calculates the combined ISP of active engines
GLOBAL FUNCTION currentISP {
   LIST ENGINES in engineList.
   SET sumOne to 0.
   SET sumTwo to 0.
   FOR eng in engineList {
      IF eng:IGNITION {
         SET sumOne to sumOne + eng:AVAILABLETHRUST.
         SET sumTwo to sumTwo + eng:AVAILABLETHRUST/eng:ISP.
      }
   }
   IF (sumTwo > 0) {
      RETURN sumOne / sumTwo.
      // returns -1 if no active engines
   } ELSE {
      RETURN -1.
   }
}

   // reduce throttle function
GLOBAL FUNCTION reduceThrottle {
   PRINT " ".
   PRINT "Reducing throttle.".
   SET reduceTime to startReduceTime*(-1)*LN(0.1)/0.9.
   SET startTime to TIME:SECONDS - 0.5.
   SET stopTime to TIME:SECONDS + reduceTime - 0.5.
   SET scale to CONSTANT:E^(-0.9/startReduceTime).
   LOCK THROTTLE to scale^(TIME:SECONDS - startTime).
   WAIT UNTIL TIME:SECONDS > stopTime.
   LOCK THROTTLE to 0.1.
}

   // starts the burn
GLOBAL FUNCTION startBurn {
   PARAMETER startTime.
      // 3 second countdown
   WAIT UNTIL TIME:SECONDS > (startTime-3).
   PRINT " ".
   PRINT "Starting burn in ...".
   PRINT "3".
   WAIT 1.
   PRINT "2".
   WAIT 1.
   PRINT "1".
   WAIT 1.
   PRINT "Locking throttle to full.".
   LOCK THROTTLE to 1.
}

   // kills throttle when burn is complete
GLOBAL FUNCTION endBurn {
   PARAMETER mNode.
   PARAMETER startVector.
   WAIT UNTIL maneuverComplete(mNode, startVector).
   PRINT " ".
   PRINT "Burn Complete.".
   PRINT " ".
   LOCK THROTTLE to 0.
   UNLOCK STEERING.
   SAS ON.
   // REMOVE mNode.
   WAIT 5.
}