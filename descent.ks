//Title: Descent Program
// Author: Atonsis
// Description: This program will run the descent sequence after the deorbit burn is complete. 
// It will point retrograde, jettison the service module, deploy the drogue chutes, and then deploy the main chutes.

clearscreen.
print " ".
print " ".
print "Running Descent Program.".
sas off.
rcs on.
wait 2.
print " ".
print "Pointing Retrograde.".
lock steering to ship:retrograde.
wait until vAng(ship:facing:vector, ship:retrograde:vector) < 0.5.

wait until alt:ship < 80000.
print " ".
print "Service/Deorbit Module Jettison.".
stage.

wait until alt:radar < 8000.
print " ".
print "Drogue Chutes Deployed".
AG9.

rcs off.
unlock steering.

wait until alt:radar < 3000.
print " ".
print "Drogues Cut. Main Chutes Deployed.".
AG10.

wait 2.

print " ".
print "Descent Program Complete.".