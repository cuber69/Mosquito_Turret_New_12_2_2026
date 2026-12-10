# Mosquito Turret: project specs

Follows design log Part 13. No hardware has been tested.

## Hardware
| Part | Choice |
|---|---|
| Host | Windows 11, Python 3.10+, GTX 1650 4 GB for inference |
| Controller | ESP32-S3 |
| Stereo eyes | 2x InnoMaker OV9281 USB (mono global shutter), 18 cm baseline, pan only, 90 degree lenses, tilted up 15 degrees, 850 nm IR light |
| Sniper | ELP AR0234 USB 3.0 colour, telephoto M12 lens (20-25 degrees), pans and tilts, white spotlight |
| Tilt servo | Smraza 45 kg 180 degree, 300 Hz, 500-2500 us, separate 8.4 V supply |
| Pan servo | Stand needs near-360 travel. Feetech STS3250 suggested (12 V bus servo), not yet decided |

## Pins (ESP32-S3, confirm against the actual board)
Pan 4, tilt 5. Camera sync pin not assigned yet.

## Motion
- Pan 90 is straight ahead. Tilt -15 to +60 degrees from horizontal.
- Stand: pan -90 to 270 (+/-180, cables never wrap further), stops -54, 18, 90, 162, 234.
- Wall: pan 0 to 180, stops 30, 90, 150.

## Serial (current)
115200 baud text: `MODE WALL|STAND`, `PING`, `STOP`, `SEARCH`, `AIM <pan> <tilt>`, `STATUS`.
Motion stops and holds after 500 ms without a valid command.

## Classes (IDs 0-8)
Engage: mosquito, midge, lovebug, wasp. Hard abort: bee, dragonfly, cicada, person, animal.

## Firing
Not implemented. Design requirement: disarmed by default, arming key, manual approval for every
shot, hardware emergency stop, no autonomous firing.

## Not yet implemented
- Binary serial protocol (921600 baud, 50 ms watchdog)
- 120 Hz camera sync
- Aiming ahead of a moving target; camera-to-barrel offset
- Threaded camera capture
- Stereo calibration and rectification
- Sniper classifier and interlock in the app
- Real pan driver for stand mode
