//Title: Disposal Program
// Author: Atonsis
// Description: This program is designed to safely deorbit a spacecraft 
// by performing a retrograde burn. Meant for upper stages or decommissioned satellites.

clearscreen.
print " ".
print " ".
print "Running Disposal Program.".
sas off.
rcs on.
wait 2.
print " ".
print "Pointing Retrograde.".
lock steering to ship:retrograde.
wait until vAng(ship:facing:vector, ship:retrograde:vector) < 0.5.
print "Retrograde lock achieved.".
print "Initiating Deorbit Burn.".
print "3...".
wait 1.
print "2...".
wait 1.
print "1...".
wait 1.
lock throttle to 1.
wait until ship:periapsis < 0.
lock throttle to 0.
print "Engine shut down.".
unlock throttle.
wait 2. 
print " ".
print "Deorbit Burn Complete.".
