// Title: CrewBoot
// Description: Loads Deorbit and Descent programs. 
// Then Switches the volume to archive.

IF (STATUS = "PRELAUNCH") {
   CORE:PART:GETMODULE("kOSProcessor"):DOEVENT("Open Terminal").
   switch to 1.
   copypath( "0:/deorbit", "1:/deorbit").
   copypath( "0:/descent", "1:/descent").
   print "Loaded Flight Programs.".
   SWITCH TO 0.
   PRINT("Volume switched to archive."). 
}