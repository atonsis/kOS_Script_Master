//Title: Deorbit Program
// Author: Atonsis
// Description: This program will deorbit the ship by performing a 
// retrograde burn until the periapsis is below 0, then it will run the descent program.


clearscreen.
print " ".
print " ".
print "Running Deorbit Program.".
sas off.
rcs on.
wait 2.
print " ".
print "Pointing Retrograde.".
set sasmode to ship:retrograde.
wait until vAng(ship:facing:vector, ship:retrograde:vector) < 0.5.
lock throttle to 1.
wait until ship:periapsis < 0.
lock throttle to 0.
unlock throttle.
wait 2. 
print " ".
print "Deorbit Burn Complete.".
runOncePath("1:/descent.ks").
