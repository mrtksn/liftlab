# Daylight and weather

The 3D view can have a sky: a sun that moves with the time of day, its shadows, clouds, haze, rain, storms and snow, the moon, stars and lit windows at night. **Settings → View → Daylight and weather** switches it. Off, the view is the plain one, exactly as it was before there was a sky.

It is a picture. The time, the weather and the switch are the viewer's (this browser's), not the map's or the design's, and nothing in the physics or in a sensor reads them: a flight is the same at noon, in a storm and with it off. The picture a simulated drone's floor camera is given is drawn plain (`dayPlain`), whatever the view shows. The onboard camera's inset, which is for you to look at, has the sky.

## Settings

- **Time of day**: a slider over the sky's own colours, in steps of 5 minutes, with its marks: Dawn, Sunrise, Morning, Midday, Golden hour, Sunset, Blue hour, Night. Each mark is also a button. All but Midday and Night are heights of the sun, so they stay true when the place or the season in `daylight.json` changes.
- **Weather**: Clear, Cloudy, Overcast, Fog, Rain, Storm or Snow, or **From the map**, which follows the map's humidity and wind.
- **Plain view while editing a design** (ticked at first): in Edit, in the Computers view and while a part is imported, the plain view comes back by itself.

The switch is a layer like the others (`day` in `LAYERS`, `js/view3d.js`), so a button for it can be put on the view, the presets have it (Drone only is without), and the AI agent's `set_view` works it, with `hour` and `weather`.

## What the map's environment does to it

| Environment | On the view |
|---|---|
| Wind speed, Wind toward, Turbulence | Which way and how fast the clouds go; the slant of rain and snow, with the gusts the drone feels |
| Air temperature | At 1 °C and below rain falls as snow, and snow settles; hot air is hazy and warm, cold air blue |
| Air pressure | Thin air: a deeper blue, a clearer view |
| Light | How bright all of it is |
| Ground texture | The ground's grain, from gravel down to 0, water |
| Humidity (the field `humidity`, where the view looks) | How far you see; with the wind, the weather when it is From the map |

## The colours

What the light falls on has colours of its own in each theme, light and dark: `--day-ground`, `--day-pave`, `--day-bldg` (three stones), `--day-window` and so on in `css/tokens.css`. The sky's are in `defaults/daylight.json`, by the sun's height; `themes` there makes a theme's daylight dimmer or brighter. What is drawn over the scene (force arrows, lines, the drone) takes the light or the dark palette, whichever reads against the sky at that hour (`day.tone`).

`defaults/daylight.json`:

- `start`: `hour`, `weather`, `plainEdit`. `sun`: `latitude` and `declination` [°] (the season: 23 in June, −23 in December), and `north`, where north is on the map [° from X, counterclockwise].
- `marks`: each a `label` and an `hour`, or a height of the sun (`el` [°]) before or after noon (`half`: `am`, `pm`). `names`: what an hour between the marks is called, by the sun's height.
- `sky`: the colours and strengths at each height of the sun; between two, a mix.
- `weathers`: `cover` (clouds, 0 to 1), `grey`, `dark`, `sun` (how much of it comes through), `view` (how far you see [m], four times that in the full-scale city), `rain`, `snow`, `lightning`.
- `auto`: From the map takes the first line that holds; a range is from, up to.
- `map`: `view` (the clearest [m]), `freeze`, `hot`, `cold` [°C], `darkest` (how bright it is with the map's Light at 0).

Lightning is a soft flicker, at most one in six seconds, and none when the system asks for less motion. Rain, clouds and snow go at the simulation's speed and stop when it is paused.

## The code

`js/daylight-model.js` has the arithmetic (the sun, the sky at a height, the weather, `dayLook`), without a page. `js/daylight.js` draws it: `dayMaterials` before the view's materials are made, `daySwitch` and `dayFrame` each frame. The controls are `vsDay` in `js/view-settings.js`. One shadow map (2048², 1024² on a phone) follows what you look at. On an M1 at 1600 × 1000 @2x it adds 2 to 5 ms to drawing a frame.

`node tools/test_daylight.js` checks the arithmetic, `node tools/test_daylight.cjs` the page.
