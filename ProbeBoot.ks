// Title: BasicBoot
// Author: Atonsis
// Description: Loads Disposal program.
// Then switches the volume to archive.

IF (STATUS = "PRELAUNCH") {
   CORE:PART:GETMODULE("kOSProcessor"):DOEVENT("Open Terminal").
   switch to 1.
   copypath( "0:/disposal", "1:/disposal").
   print "Loaded Flight Programs.".
   SWITCH TO 0.
   PRINT("Volume switched to archive."). 
}