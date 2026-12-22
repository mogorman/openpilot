# A fork of jvePilot

This is a fork of [jvePilot](https://github.com/j-vanetten/openpilot) by j-vanetten. The Chrysler and Jeep work started there. Credit for jvePilot goes to the original developer. This is not the original project.

It is jvePilot brought up to the latest openpilot 1.0, with some extras.

It runs on a comma 3X and a comma four. The original comma 3 cannot run this branch. Use the beta: [jvePilot-beta](https://github.com/Miniz199922/openpilot-jve/tree/jvePilot-beta).

Install: see [APPLY.md](APPLY.md).

## What you get

- It steers for you. On a Grand Cherokee, city turns are calmer, so it does not swing wide. Highway driving feels like normal 1.0.
- The wheel stays light when you are parked, in reverse, or making a slow parking turn.
- Speed is still your car's own cruise. This build does not take over the gas and brake.
- A red line shows beside the green path when a car is in your blind spot. It is the same length as the green path and sits next to it, not on top of it. Left is the left side. Right is the right side.
- When cruise is slowing for a car ahead, the path shifts from green toward red.

## On the screen

- In Developer, **Street names** shows the road name at the bottom in plain white text. Off hides it. It needs the map for that road. After the map is saved, the name still shows with no signal. A new area with no signal stays blank.
- In Developer, **Download this county street name data** saves the streets for the county you are in. The button says Working, then Saving, then Saved. If the county site does not answer, it saves about 12 miles around the car instead. If the comma map does not answer, it uses the public map. The receiver only turns on while this download is running, and the car does not have to be started.
- In Developer, **Driver camera in reverse** shows the camera that faces you while the car is in reverse. The Reverse Gear message is hidden on that view. Off keeps the road camera.
- In Developer, **Chime when the path lengthens** plays the comma's engage chime once when you are stopped and the short path stretches out. It also sounds if the car ahead pulls away. Off does nothing.

## White Panda

A White Panda works with this.

On a Grand Cherokee, openpilot will try to steer at any speed, even without a White Panda. The Jeep can still ignore the wheel at a crawl unless the panda is installed.

A Pacifica is asked to steer at any speed the same way as the Grand Cherokee. The panda still has to be installed for that wheel to turn at a crawl. A Ram still will not steer under about 39 mph unless a White Panda is installed.

## The speed on the screen

The number on the comma is 2 mph higher than the wheel speed, so it matches the dash. The car still uses the real speed.
