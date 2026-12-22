# jvePilot on openpilot 1.0

This branch is stock openpilot 1.0 plus a boot overlay. You do not edit files on the comma.

Install:

https://installer.comma.ai/Miniz199922/openpilot-stock/jvePilot-1.0

The first boot compiles the panda safety change. That is slower than a normal reboot. Later boots are normal.

What the overlay turns on:

- White Panda bits on every Chrysler steering command. The low-speed bit is on only while openpilot is actually steering.
- Jeep Grand Cherokee and Pacifica software speed floor off, panda or not. A Ram keeps about 39 mph unless a White Panda is seen or `jvePilot.settings.steer.noMinimum` is set.
- ACC On by itself for the first few seconds after openpilot starts, until the car reports ACC available.
- The wheel stays light in park, reverse, and a slow parking turn.
- The comma shows wheel speed. The dash reads a little higher.
- A red line beside the green path when a car is in your blind spot.

The car's own cruise still does the speed. Vision longitudinal is not part of this release.

See [README.md](README.md) for the details.
