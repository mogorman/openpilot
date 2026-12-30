# A fork of jvePilot

This is a fork of [jvePilot](https://github.com/j-vanetten/openpilot) by j-vanetten. All the Chrysler and Jeep stuff started with him, so credit for jvePilot goes to him. This isn't the original project.

Basically it's jvePilot moved up to openpilot 1.0 with a bunch of extra stuff thrown in.

It works on a **comma 3X** and a **comma 4**. Got an original comma 3? This won't run on it, so grab [jvePilot-beta](https://github.com/Miniz199922/openpilot-jve/tree/jvePilot-beta) instead.

[How to install](APPLY.md)

## Where the settings are

Pretty much everything here lives in **Settings > Developer**.

On a comma 4, tap the screen to get to the home screen, tap the left side to open settings, then swipe all the way to the end and hit **developer**. Hold down on a setting to see what it does.

## Steering

- **Steering without hitting set.** Have ACC on, be in drive, buckle up, and it'll steer. You don't have to set a speed first.
- **Keeps steering when you brake.** Tapping the brakes won't kick the steering off.
- **Chiller in the city.** Under about 45 mph the steering is toned down so it doesn't swing wide on turns. On the highway it feels normal.
- **Light wheel when you're parking.** Steering backs off in park, reverse, and neutral, when you're barely moving, and when you're cranking the wheel in a parking lot.
- **Seatbelt has to be on** for it to steer.

### Turning steering off

Hit the lane keep (LKAS) button on your dash and the comma stops steering. Hit it again to turn it back on. It remembers what you picked, even after you shut the car off. This is for Jeep and Pacifica, and it doesn't do anything when Long is on.

### White Panda

- **Got one?** It'll steer at low speeds too, starting a little above walking speed.
- **Don't have one?** It acts like stock. On a lot of these cars that means no steering until around 39 mph.

You don't have to set anything up. It figures out on its own if you have one.

## Normal cruise (Long off)

This is the default. Your car's own ACC still handles the gas and brakes, and the comma nudges the speed based on what it sees coming up, like slowing down for curves. It won't go over the speed you set.

- **Tap** set + or set - to jump 5 mph, to the next round number. So 31 goes to 35.
- **Hold** it to move 1 mph at a time.
- **Resume** brings back the last speed you had set.
- The driving personality (aggressive, standard, relaxed) changes how hard it picks speed back up. You can switch it in settings or with the follow distance button on the wheel.

### ACC on at start

Turns ACC on for you when you start the car. It's on by default. Turn it off if you'd rather do it yourself.

### Brake hold

For Grand Cherokee and Pacifica. When ACC brings you to a stop, this keeps holding the brake. When the car in front takes off, it lets go and tries to get going again. Hitting the gas, the brake, or cancel also lets go.

It's off by default. You can't use it with Long on, since Long already handles that.

## Long (the comma drives the speed)

Long is short for "longitudinal." With it on, the comma runs the gas and brakes off the camera instead of your car's ACC. It follows the car in front, slows for curves, tries to stop for red lights and stop signs, holds the brake when you're stopped, and gets going again on its own.

**Heads up, this is still experimental.** It can miss a light or a stop sign, and it might turn off your car's automatic emergency braking. Keep your eyes up and be ready to brake. Most of the testing has been on a Grand Cherokee.

### How to turn it on or off

1. **Turn the car off first.** Do this every time you switch Long on or off.
2. Go to **Settings > Developer** and flip **openpilot Longitudinal Control (Alpha)**. On a comma 4 it's called **alpha longitudinal**.
3. Confirm it and start the car back up.

It stays however you left it, even after a reboot.

### How to use it

1. **Leave ACC off.** If it's on, turn it off. With Long on, it won't turn ACC on for you.
2. Buckle up and **just hit set.** That turns Long on at whatever speed you're going.
3. **Tap** + or - to change the speed by 1 mph. **Hold** it to jump 5. Yeah, it's backwards from normal cruise.
4. Hit the brake or cancel to stop it. **Resume** brings back your last speed.

If you turn ACC on while Long is enabled, you'll just get your car's regular ACC.

Got a White Panda? It'll still steer without you hitting set once you're over about 4 mph.

The driving personality setting (aggressive, standard, relaxed) changes how much room it leaves behind the car in front. At low speeds the view zooms out so you can see your hood.

## On the screen

- **Green Traffic Light Alert (Beta).** You're sitting at a light with nobody in front of you, it turns green, and you get a chime. It only goes off once per stop. Off by default.
- **Driver camera in reverse.** Shows the camera facing you while you're in reverse. Off by default.
- **Blind spot line (3X only).** If someone's in your blind spot, a red line shows up next to the path on that side.
- **Braking path (3X only).** When cruise is slowing down for the car ahead, the path goes from green toward red.

## Street names and speed limit

You've gotta download the streets first or none of this shows up.

### Downloading streets

1. Get on Wi-Fi and make sure the car is somewhere outside where it can get GPS. The car doesn't have to be running.
2. Hit **Download this county street name data** (on a comma 4 it's **street data**).
3. Wait for it to say **Saved**. It grabs your whole county, including the little neighborhood streets, starting with the ones closest to you. If it can't figure out your county, or your county is huge, it grabs about 25 miles around you.

Once it's saved, it works with no signal. If the download gets cut off, it picks back up on its own when the comma restarts or the internet comes back. Downloading a new area replaces the old one.

### The settings

- **Street names.** Shows the street you're on near the bottom of the screen. Under it, **Coming up** shows the next street ahead. It stays put in stop and go traffic. If it doesn't know the street, it just stays blank. Off by default.
- **Street name size.** Use - and + to make the text smaller or bigger.
- **Speed limit.** Puts a speed limit sign in the top right. It only shows up if the map has a limit for that road, and it doesn't change your speed. On by default.

## Extra settings

- **Always-on steering** keeps steering while ACC is on with no speed set. Off requires cruise to be engaged.
- **ACC eco level** cycles off, eco 1, and eco 2. Eco caps how far the set speed may climb above your current speed and how fast it climbs.
- **Slow in curves** eases off the speed for the curvature ahead so you do not have to.
- **Reverse ACC +/- steps** makes a quick tap of the cruise buttons change the speed by 5 mph and a hold change it by 1.
- **Auto follow distance** picks the gap bars for your speed. The three speeds under it set where each gap change happens.
- **Steer-loss chime** beeps when the speed drops below what the steering needs. Off stays quiet.
- **Blind spot highlight** draws a red band beside the path when a car is detected alongside you. **PID steering** and **Low-speed steering** carry over the beta's finer tuning knobs: the older steering tune and steering below the stock minimum speed.
