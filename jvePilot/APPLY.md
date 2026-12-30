# How to install

On your comma, pick custom software and put in this link:

https://installer.comma.ai/Miniz199922/openpilot-stock/jvePilot-1.0

The first time it starts up takes longer than usual. That's normal, just let it finish. After that it boots like normal.

Works on a comma 3, comma 3X, and comma 4.

Once it's installed, all the extra settings are in **Settings > Developer**. On a 3X you can also switch branches from the Software settings whenever you want.

Check out [what this does](README.md) for the full rundown.

What the overlay turns on:

- White Panda bits on every Chrysler steering command. The low-speed bit is on only while openpilot is actually steering.
- Jeep Grand Cherokee and Pacifica software speed floor off, panda or not. A Ram keeps about 39 mph unless a White Panda is seen or `jvePilot.settings.steer.noMinimum` is set.
- ACC On by itself for the first few seconds after openpilot starts, until the car reports ACC available.
- Always-on steering while ACC is ready, with no speed set. `AolcEnabled` in Developer turns it off.
- Eco accel levels, slow-in-curves, the steer-loss chime, the reverse +/- step flip, and auto follow distance, all tunable in Developer.
- The wheel stays light in park, reverse, and a slow parking turn.
- The comma shows wheel speed. The dash reads a little higher.
- A red line beside the green path when a car is in your blind spot.
