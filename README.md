# Quake Desk, 4.3 inch

Freenove FNK0115B, 480 by 272. The pages are drawn at 800 by 480 and fitted onto this glass.

Version on the desk: 1.0

This desk reads earthquakes the USGS has already posted. It is not a warning alarm.

## Folders

`sketch/quake_desk` is the sketch. Open `quake_desk.ino` in that folder. It holds the ino, the USA map, the world map, and the touch files.

`libraries` has three folders.
GFX Library for Arduino 1.6.8.
TJpg_Decoder 1.1.0.
ArduinoJson 7.4.2 by Benoit Blanchon. That is the library kept for these desks. It is not Arduino_JSON.
The sketch includes GFX and TJpg_Decoder. ArduinoJson is in this folder so the same copy is here.
Copy those folders into the Arduino libraries folder.

`ota` is what the desk downloads.
CHECK reads `ota/version.txt`.
INSTALL reads `ota/quake_43.bin`.

The desk looks at

https://github.com/stefi01/Earthquake-world-Monitor-4.3-

`ARDUINO-IDE.txt` is the Tools menu for this board.

`Earthquake-Desk-User-Manual.pdf` is the printed manual.

## Update from the desk

SET, then ABOUT, then CHECK FOR UPDATES.
If `ota/version.txt` is a higher number than the version on the desk, tap INSTALL.
Leave the desk plugged in until it restarts.

A desk already on 1.0 says the newest firmware is already installed.
Raise the version in the sketch and in `ota/version.txt` together when you ship a newer bin.
Flash this export from USB once so the board is pointed at this page.
