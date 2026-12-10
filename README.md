# Mosquito turret: pre-hardware code

See PROJECT_SPECS.md for the design.

## Try it (no turret hardware needed)
Needs Windows, Python 3.10+ and g++ (for example MinGW-w64 from MSYS2). In PowerShell, from
the project folder:

1. Install the Python packages. This includes Ultralytics, which installs PyTorch; the CPU
   version is fine for trying it.

       pip install -r host_vision/requirements.txt

2. Build the simulated turret. The app looks for it at exactly this path:

       $out = "$env:TEMP\turret_build"; mkdir $out -Force
       g++ -std=c++17 -static -Iesp32_firmware/main esp32_firmware/main/turret_core.cpp esp32_firmware/sim/sim_main.cpp -o $out\sim.exe

3. Double-click `Run_ARMOR_with_detection.bat`.
4. Pick a mode, press **Connect**, then **Search & track**:
   - **Simulator:** a synthetic room with a moving target; the turret follows it.
   - **Webcam test:** move something in front of your webcam and the turret follows it.
     Tick **Detect mosquito + person** to run the trained models on the webcam picture.

To run the tests, see **Run on a PC** below.

## The app
Start it with `Run_ARMOR_with_detection.bat` (see **Try it**), or double-click a built
`Mosquito_Turret_ARMOR.exe` (no **Detect**). Pick a mode, press **Connect**, then **Search & track**.

- **Simulator:** synthetic cameras and motors.
- **Webcam test:** your webcam (the **Left eye** choice), simulated motors.
- **Real cameras + motors:** three cameras and the ESP32 (untested).

**Find cameras...** shows a snapshot of each camera so you can assign roles.
**Collect images** (off by default) saves to `datasets/captures/` next to the app, for labeling.

**Settings** (press **Apply & save**): aim-ahead delay, measured salt speed (adds flight time),
regulator pressure (a note only) and maximum tracking distance. Green box: target now.
Yellow box: expected position. Webcam test does not use these.
Press **q** to close. STOP, Space or Esc stops motion (software only: keep a physical power switch).
Rebuild with `host_vision/build_exe.ps1`.

## Layout
- `esp32_firmware/main/` firmware (`turret_core` is plain C++, `main.cpp` is the Arduino glue)
- `esp32_firmware/sim/`, `test/` PC simulator and tests
- `host_vision/` detection, stereo depth, tracking, safety interlock, serial link

## Run on a PC
From the project folder, in PowerShell. Build outside OneDrive:

    $out = "$env:TEMP\turret_build"; mkdir $out -Force
    g++ -std=c++17 -static -Iesp32_firmware/main esp32_firmware/main/turret_core.cpp esp32_firmware/test/test_core.cpp -o $out\test_core.exe
    & $out\test_core.exe
    g++ -std=c++17 -static -Iesp32_firmware/main esp32_firmware/main/turret_core.cpp esp32_firmware/sim/sim_main.cpp -o $out\sim.exe
    cd host_vision
    $env:TURRET_SIM = "$out\sim.exe"
    python -B -m unittest -v
    python -B demo.py $out\sim.exe

## Serial protocol (115200, one line each way)
`MODE WALL|STAND`, `PING`, `STOP`, `SEARCH`, `AIM <pan> <tilt>` reply `OK`; `STATUS` replies
`STATE <IDLE|AIM|SEARCH> <pan> <tilt> <settled>`; bad input replies `ERR ...`.
Tilt is degrees above horizontal. Moving stops if no valid command arrives for 500 ms.

## Not done
- No firing or effector control. The interlock only returns a verdict that nothing consumes.
- No trained classifier (the app does not run the safety interlock). The model needs all nine classes in `turret/config.py`.
- No calibration or rectification; the vision code assumes rectified images.
- Hardware mode is untested: cameras are picked by number, with no trigger sync.
- No STS3250 pan servo driver. The real firmware refuses stand mode, so untick
  **Stand mode** to connect to the current firmware.
- Firmware never built for an ESP32; `platformio.ini` is untested.

## Open design questions
- Stereo cameras ride the pan axis. The tracker shifts its background with each pan
  move so it keeps seeing while the turret follows a target. This needs accurate
  calibration (focal length, centre, pitch): if a shift looks wrong, the tracker
  relearns the background instead, and goes blind for about half a second.
- A telephoto camera sees a narrow view and can miss a person beside the target.
  Person/animal detection needs a wide view too.
- Parallax between cameras and barrel is ignored.

## When hardware arrives
1. Check the board type and pins in `config.h`; build the firmware.
2. Test servos unloaded. Use a separate 8.4 V supply with common ground, and a physical power switch.
3. The first move at power-on is full speed: keep clear.
4. Find the level tilt angle and the direction of both axes.
5. Calibrate the stereo pair and fill in `turret/config.py`.

## Adding more labelled pictures
The goal is a high score on pictures from **your own cameras**: downloaded close-ups
are easy and say little about the turret.

1. Collect pictures with the app (**Collect images**, webcam or sniper camera): real
   mosquitoes at real distances, different backgrounds and light. Also collect pictures
   with **no mosquito**: flies, gnats, dust, specks, empty walls.
2. Upload them to a CVAT task, export it (**Ultralytics YOLO Detection**, without images)
   and let the model draw first guesses:

       python host_vision\make_prelabels.py PATH_TO_EXPORT.zip PRELABELS.zip

   Upload PRELABELS.zip to the task (**Upload annotations**), then fix the boxes: delete
   wrong ones, draw missed ones. Box every mosquito and every person. Leave pictures
   with nothing in them empty.
3. Export again and run:

       python host_vision\add_labels.py PATH_TO_EXPORT.zip --include-empty
       python host_vision\train_pipeline.py --mode verify-dataset
       python host_vision\train_pipeline.py --mode train --allow-missing-classes
       python host_vision\train_pipeline.py --mode evaluate

   Only use `--include-empty` when you have checked **every** picture in the job: it
   adds pictures without boxes as "no mosquito here" examples.
4. Repeat. Watch the **your cameras** mosquito line of `evaluate`; it needs at least
   100 test boxes before the number means much.

**Detect** in the app uses the standard YOLOv8n for people (whole picture) and
`practice_partial.pt` for mosquitoes, in a full-resolution square around the tracked
target (yellow dashed box) like the sniper camera.
