//Title: Copy
// Author: Atonsis
// Description: Copies the deorbit and descent files from the 0 drive to the 1 drive.

clearscreen.
switch to 1.
copypath( "0:/deorbit", "1:/deorbit").
copypath( "0:/descent", "1:/descent").

