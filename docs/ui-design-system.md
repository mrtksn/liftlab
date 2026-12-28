# Shared UI and theme

LiftLab uses native DOM components in `js/ui-components.js`. Both tab bars are instances of one component, configured in `js/ui-shell.js`. Feature modules supply content and callbacks; components own labeling and common interaction. CSS components own appearance. Simulation, formulas, board runtime and agent tools remain separate.

The look is sameline.world's, which grew out of LiftLab's and appwared.com's: the scene fills the window and rounded glass floats on it. The interface has no colour of its own, so a colour always means something: a force, a part, a source, a state. Light and dark follow the system.

## The rules

1. **A fill can be pressed.** A control has a soft fill (`--fill`, `--hover` under the pointer) and full-contrast text. What only informs is grey, without one.
2. **On is a solid fill.** Black, or white in the dark: the open tab, the chosen one of a few, a switch that's on. Never an outline: the only outline is the keyboard's focus.
3. **What belongs together is one shape.** Pause and Reset, Follow and its extra Chase: neighbours of a set share one piece of glass (`sets` in `defaults/view-buttons.json`), one of a few is a `.seg`, and tabs lie in one track (`.ui-tabs`, `.lab-tabs`), like the views in the top bar. An extra is faint until what it adds to is on. Elsewhere space makes the groups: little inside one, much between two. A hairline only between sections and the rows of a list.
4. **Pills and nested corners.** A control's ends are round (`--radius-pill`); a box inside a box has the outer corner less the padding between them (`--radius-panel`, `-dialog`, `-card`, `-control`).
5. **Glass only on the scene.** The top bar, from edge to edge of the window, the panels and what floats on the view are glass. In a panel controls are plain fills, and what opens over one (`.ui-pop`, `.ui-dialog`) is a solid sheet. Never glass on glass. Small glass has full-contrast text only. A box whose controls have fills of their own (the view's axes) may be clearer (`--clear`). A box whose controls have fills of their own (the view's axes) may be clearer (`--clear`).
6. **Quiet until needed.** A pin, a row's ×, Save, Undo and Redo show when there is a use for them, in room of their own: nothing moves. An icon alone where it says it (with its name in the title and for a screen reader); labels are one to three words; a longer explanation goes behind the heading's *i* or in a title.
7. **Numbers are in the page's type** with even widths (`tabular-nums`). The typewriter's is for code.

**To change how something looks everywhere, change it once:** a colour, size, corner, the glass (`--pane`, `--glass`, `--blur`) in `css/tokens.css`, a button, field, menu or notice in `css/components.css`. Open `tools/components.html` to see every component in every state, in light and dark.

No React, Tailwind or bundler is required. Native controls preserve browser keyboard behavior, while live readouts update existing nodes instead of rebuilding a component tree.

## Where to change the design

| File | Responsibility |
|---|---|
| `css/tokens.css` | Both palettes, semantic colors, fonts, type sizes, spacing/density, radii and focus settings |
| `css/base.css` | Document defaults and resets |
| `css/components.css` | The component library: each component drawn once (below) |
| `css/charts.css` | Charts, the airframe from above and the motor test, for the Flight tab and the FC lab |
| `css/pages/` | The FC lab's own layout and the console |
| `tools/components.html` | The gallery: every component, in its states |
| `tools/test_design_tokens.js` | The check: no colour, type size, corner or shadow outside the tokens, no unknown token, no component missing from the gallery |
| `css/features.css` | Simulator layouts and feature states, including the buttons on the view, formula editors and wiring overview |
| `css/layout.css` | Responsive arrangements and reduced-motion rules |
| `css/style.css` | Entry point importing these files in order |
| `js/ui-components.js` | Shared factories and interaction helpers |
| `js/ui-shell.js` | Editor/readout tab data and feature callbacks |
| `js/section-nav.js` | Shared section navigation for both scrolling panels |

Each colour is a pair, `--palette-NAME-light` and `--palette-NAME-dark`, used as `--NAME`. `--accent` is the interface's black (white in the dark): primary actions, the chosen one. `--mark` is the blue of what is picked or aimed at in the 3D view and the charts, `--thrust` the force. Change radius and font tokens to restyle common elements. `--density` scales spacing; fixed dimensions for the 3D view and flight pads stay in layout rules. Source badges and 3D visualization colors also use theme tokens. Keep palette literals in the token file and reference semantic variables elsewhere.

The system theme is automatic. A host can set `data-theme="light"` or `data-theme="dark"` on the document root to override it; removing the attribute restores system behavior.

## The components

An element has its component's class and, beside it, its feature's: `class="dock-menu ui-pop"`. The component draws it, the feature places it.

| For | Class |
|---|---|
| Button | `.btn` with `.primary`, `.danger`, `.sm`, `.xs`, `.icon`, `.tog` (on/off); `.icon-btn`, `.ui-link` |
| One of a few | `.seg` with `-sm`, `-xs`, `-fill`, `-speed`, `-text`; `.ui-option` for a row |
| Tabs | `UI.tabs`: `.ui-tabs` / `.ui-tab`, `.lab-tabs`. Whatever swaps the content under it in a panel is tabs, as wide as the card; a `.seg` sets a value and is as wide as its options |
| Text | `.ui-heading`, `.ui-label`, `.hint`, `.steady` (keeps its room while its words change) |
| Fields | `.ui-field`, `.ui-control`, `.field` (a number with its slider), `.check`, `.code`, `.ui-output` |
| Frames | `.panel`, `.sec`, `.ui-card`, `.fold` (opens with +) |
| A guide | `.ui-steps`: the steps listed, one on screen, Back and Next |
| What floats | `.ui-pop` (a menu) with `.ui-menu-head` and `.ui-menu-item`, `.ui-float` (over the view), `.ui-dialog` |
| Marks | `.ui-tag` (a kind; its colour in `--tag`), `.ui-chip`, `.count`, `.ui-dot`, `.ui-meter` |
| Lists | `.kv`, `.ui-table` |
| Notes | `.ui-notice` and `.ui-status` with `.good`, `.warn`, `.bad` |
| The program's controls | `.rt-press`, `.ui-switch`, `.ui-keep`, `.ack` |

A new component goes in `css/components.css` and in the gallery. `tools/esc-control` and `tools/pi-bench` are pages with their own servers; their styles repeat the tokens they need.

## Component patterns

Factories return native elements and accept native attributes/events, preserving the caller's `class`. Use the same factory and variant when controls have the same purpose. Use `el()` for structural markup, not another implementation of a shared control.

```js
const save = UI.button({ variant: 'primary', text: 'Save', onclick: saveDesign });
const board = UI.choice({
  label: 'Board', options: [[0, 'Off'], [1, 'Flight controller']],
  value: 1, commit: true, onChange: assignBoard,
});
const field = UI.field({ label: 'Board', hint: 'Where this device is wired.' }, board);
const card = UI.card({ class: 'hw-device' }, field, save);
```

- `UI.button`, `input`, `select`, `textarea`: native controls with shared styling/focus hooks. Buttons default to `type="button"`; `variant` adds `.btn` chrome (for example `primary`). Classes such as `btn`, `icon-btn`, or a segmented-control parent express the other visual variants.
- `UI.field`: visible label and optional help associated with a direct or grouped input; `layout: 'inline'` selects an inline field.
- `UI.choice`: data-driven options and change callback. `commit: true` defers keyboard stepping until Enter or blur for changes that reset flight; pointer selections apply immediately.
- `numField`: shared slider/number field with unit conversion, typed values beyond the slider when allowed, hard bounds and an optional disabled reason. Returns `{node, refresh, setOff}`.
- `UI.card`, `section`, `status`: shared containers and native status region. Feature classes add layout/state, not duplicate default card chrome.
- `UI.details`: native disclosure with title, initial state and optional `onToggle`. `UI.bindDisclosure` handles existing button/body disclosures, including guarded activation and lazy feature rendering.
- `UI.steps`: a guide, for a job done in order (Install). One step on screen, one thing to do in it, one primary button; what only some people need is a closed `.fold` at the step's end. A step with an `action` of its own is ticked by the code once that's done (`tick`), another by going on from it. `hold` keeps it in place while something runs, `say` answers beside Next.
- `UI.tabs`: selection, disabled tabs, ARIA relationships, arrow/Home/End navigation, roving focus and optional persistence. Supply tab/panel IDs, labels and optional icons/badges. Construction only renders initial DOM; call `restore()` or `select()` during bootstrap after feature modules load.
- `moreButton` / `moreOpen`: the Detailed settings dialog, the whole card in one window. It borrows the card's settings, both those in view and its `.more-f` ones, and gives them back when it closes. A block mixing the two is opened up so each setting keeps its group. A `.lbl` heads the fields after it, and explanations longer than `MORE_ABOUT_LEN` fold under About. Save keeps the dialog's changes as one undo step; Cancel or Esc restores the design as it was when the dialog opened. The title may be `{tag, name}`.
- Fields: a field's control ends at the same right edge whatever its unit, and selects and text boxes share `--ctl-w`. A number field labelled `… · hidden` shows a *hidden* badge: a hardware trait the flight program isn't told.
- Toolbars: every control is one height, and a toolbar has at most one `primary` button (Computers: Upload).
- `menuButton`: keyboard action menu with disabled items, grouping, hints and Escape focus restoration.
- `keepFocus`, `setText`, `syncKv`, `syncChips`: preserve focus, readout selection and stable nodes during feature updates.

Static HTML controls receive shared classes at bootstrap. Generated HTML fragments must call `UI.hydrate(fragment)` or use factories. Native checkbox/radio/range behavior and specialized code-editor fonts remain intact.

To add a tab, add panel markup and an entry in `EDITOR_TABS` or `READOUT_TABS` (Simulator), `WORLD_TABS` or `WORLD_OBJECT_TABS` (Map editor); do not write a new click/keyboard handler. Keep application state, saving, board access and formula application in feature callbacks. Component construction must not silently save an initial value over persisted state.

## Verify and publish

After changing local JavaScript or CSS, refresh content fingerprints:

```sh
python3 tools/stamp_ui_assets.py
python3 tools/stamp_ui_assets.py --check
```

The tool versions HTML asset references and nested CSS imports. It leaves the external GoatCounter and Three.js URLs intact. Pages still serves static files from the repository root, without a new build step. See [deployment.md](deployment.md).

Serve the repository and open `/tools/test_ui_components.html` for nine browser DOM regression checks. Its theme picker previews shared styles. Also run existing agent, hardware, installation and driver-preset checks. Verify desktop/narrow layouts, flight controls/readouts, part editing/undo/save, formula apply/revert, driver drafts, installation guides and AI/ground panels. UI tests do not verify physical flashing or live-model reasoning.

## The scene behind the panels

With the panels side by side, the canvas is as large as the window (`sceneRoomFit`, `js/view3d.js`). The camera is aimed at the part they leave free, `.view`, by a view offset: its field and its middle are that part's, so framing, picking and labels are as if the canvas were only that large. Take a size for the view from `sceneRoom.w` and `.h`, not from the canvas.

- A panel's glass is an element of its own behind it (`.panel-glass`, `js/dock.js`). Blur or a layer (`z-index`) on the panel itself would hold back a card dragged out of it.
- In one column, with the view floating, or with Settings → View → *3D view* on *Windowed*, the canvas is `.view` and the panels are solid.
- A large window has fewer pixels per point, so it costs no more than the free part did, or `PIXELS`. On a computer that draws under 30 pictures a second for 3 s, LiftLab goes back to the windowed view, without blur (`SLOW`), unless *Full window* was chosen by hand.
- Without blur in the browser, or when the reader asked for less transparency or more contrast, all glass is solid (the end of `css/tokens.css`).

## AI chat and design HUD

Assistant replies render GitHub-flavored Markdown with pinned local Marked/DOMPurify distributions; attribution and versions are in [the vendor note](../js/vendor/markdown-README.md). User messages and tool results remain plain text. Raw HTML is shown as text, images become links, code is inert and link protocols are restricted. Parsed assistant content is cached per feed item; rebuilding the feed clones those nodes instead of reparsing unchanged replies.

The Edit viewport shows saved-design characteristics through `js/design-stats.js`, cached until geometry, environment, battery or output-limit settings change. It reuses mass-property math with saved components/rest angles and does not read live battery/health/cargo state. Only the text in the three existing flight readout spans changes: the badge, legend, font, position, transparent background and pointer behavior use the existing HUD unchanged. [Physics definitions](simulation-physics.md#design-readouts) explain the estimates.

Run `node tools/test_chat_design.cjs` for Markdown safety, design equations, mode/visibility transitions and responsive light/dark checks. Set `LIVE_URL` to verify a deployment or `TEST_SCREENSHOTS` to a path prefix for previews. Use `--hardware-gpu` for hardware-rendered screenshots. This is separate from the full flight/radio regression in `tools/test_flight_browser.cjs`.

## Selected-drone UI

The top dropdown and viewport selection bind both sidebars to one drone. The Drone gallery (below) adds another instance. Use the same native controls and HUD for every instance; the design HUD retains its transparent flight-HUD styling. Selection rebuilds controls that capture drone-local objects and restores per-drone drafts/undo/chat context. Shared map/view controls remain shared. Ownership and callback rules are in [multi-drone architecture](multi-drone.md).

## Checkpoint and rollback

The complete pre-refactor state is commit `53cf25c`, tagged `ui-before-refactor-2026-10-06`. The refactor is on `codex/ui-components`. Compare with `git diff ui-before-refactor-2026-10-06..codex/ui-components`. With a clean checkout, switching to the tag restores the original version in detached HEAD; switching back to `codex/ui-components` restores this version. Preserve subsequent local work before switching. Avoid a hard reset as a rollback shortcut.

With no drone selected both drone sidebars hide and the canvas expands. The views (Simulator, FC lab, Map editor) are tabs in the top bar, each with an icon and a name. The top row (`.shared-header`) is the same in every view and nothing in it moves between them: the logo and the views, the drone with the Drone gallery, the map, Console and Stop motors. It is the only row: below 1440 px the Drone gallery is its icon alone, and below 1280 px the drone and the map go to a row under it (on a phone the map is beside the console). When it gets tight the two lists give way before the drone's state does. The Map editor hides the drone and the map there and keeps their place. The buttons on the 3D view, play and reset among them, are a configuration: [view buttons](view-buttons.md). The build number is in the logo's own spot (`.logo-spot`, `.logo-build`) for a second as the page opens, then in its tooltip. `js/ui-mode.js` picks the phone or full layout in the page's head, so the bar doesn't move as the page opens. The readout tabs are Flight, Health, Control and Environment, with flight targets in Control. Hover shows a craft outline/name, and an empty canvas click deselects. The existing transparent HUD is retained.

## A robot that flies, or one that stays on the ground

One without a propeller drives, or stands and moves its joints (`robotFlies()`, js/drive.js). LiftLab's words speak of a drone;
`js/robot-words.js` says them of the robot there is, and says them again when that changes. A person's own words (names, programs, maps) stay.

- What code builds: `robotWords(node)` once it is built, or `robotSays(text)`. The page's HTML needs nothing.
- Where swapping words isn't enough: `data-robot-text`, `data-robot-title` and `data-robot-label` have the text, the title and the
  label for a robot on the ground. `data-robot="fly"` or `"ground"`: only there for such a robot.
- A tab: its `ground` (`label`, `title`, `icon`) in `js/ui-shell.js`. A thing the view draws (`LAYERS`) or a kind of extra physics
  (`SIM_EXTRAS`) that only a propeller has: `flies: true`.
- The document's `robotkind` event tells of a change, and `<html data-robot-kind>` has it for CSS.
- The 3D view: no target marker over a robot on the ground, without Follow it looks at where the robot started, and it comes near a
  small one that is added (`camMeet`).

`tools/test_rover.cjs` reads every tab with the rover open and fails at a word of flying.

## The Drone gallery

`js/drone-gallery.js`, from its button in the top bar: the one place where drones are named, saved, added, shared, imported and exported. The airframe's tab has none of that: a drone is its computers and program too. *On the map* has the drones there are, a row each (its picture selects it; Save, Save as…, share, ⋯, ×); *My drones* (the design library, `js/designs.js`) and *Layouts* have what can be added, a card each with its picture and figures.

- A card's picture and figures come from the design itself: `droneGalleryRead` puts it in the place of a drone made for the moment (`withDrone`), so nothing on screen changes, and `droneDesignStats` and `objectDroneFigure(null, true)` read it there. `designInto` and `presetInto` are the parts of opening a design and a layout that only fill the drone.
- A name is a field that looks like text until it's pointed at (`droneNameField`): Enter or leaving it keeps it, Esc doesn't and leaves the window open.
- Save and Save as… are one function, `saveDesign(drone, { name, over })`: over the saved one it is, or a new one. `designKept` says whether there is anything to save; it compares all but the environment (`designKey`), which is the map's. An edited drone (`designEdited`: changed since it was opened or saved, its name too) has a dot on its Save, and the gallery's button has one while any drone on the map does. That is kept with the map (`edited`), so a reload doesn't lose it.
- What is done less often is in ⋯ (`droneMoreButton`, a `menuButton` with an `icon`; `over` puts its list over everything, since the gallery cuts off what hangs out of it).
- Import… puts a shared code or a file into *My drones*; when the browser has no room, on the map.
- The cards and the renderer are the Object library's (`.object-card`, `ObjectStage`); a card is read when it first comes into sight.
- The window may stay open while drones are added, selected and removed (`fleetCanSelect` lets it). What there is to say (`designNote`) shows in it, and without a window under the top bar for a moment, in every view.

`node tools/test_drone_gallery.cjs` checks it, and the top bar at every width.

## Pins and cards over the 3D view

Every card with a heading, straight in a tab's pane, gets a pin (`js/card-pins.js`); the Ground tab's instruments have theirs (`js/gs-ui.js`). Its heading also drags it onto the 3D view (`js/card-over.js`), in the Simulator and the Map editor. New cards get both without any code of their own.

- A card over the view stays where its code put it in the page. It is placed absolutely in `.work`, which its panel doesn't clip, so what fills it, finds it or builds it again needn't know. With its tab closed, everything else of the pane is hidden (`.over-path`).
- So code that only draws while its tab is open asks `paneAsleep('paneGs')`, not `pane.hidden`. A picture that costs something is drawn only while `overSeen(canvas)`.
- A place is kept from the view's nearest edges, in this browser, for Full and Phone each. A card with `data-ratio` keeps that shape; `gs-picture` gives a card's picture the whole card there.
- A switch in Settings → View can be a card's: `card: 'paneGs|Camera'` in `LAYERS` (`js/view3d.js`). On is over the view, off is in its tab.
- The sizes are `overView` in `defaults/settings.json`.

## Map editor

The word is *map* everywhere a person reads (`tools/test_ui_words.js` checks it); `world` is only the code's name for it, in ids, classes, file names and saved data.

The Map editor uses the Simulator's dock. `makeDock` (`js/dock.js`) keeps one *space* per view: its tabs, panels, floating view and widths, under its own localStorage key. `UI_PANELS.space('sim' | 'world')` puts one on screen; `UI_PANELS.select(key)` works for a tab of either. Tabs of two spaces can name the same pane: Environment is one pane, `#paneWorldEnvironment`, in the panel of the view on screen (`environment` in the Simulator, `world-environment` in the Map editor).

The left panel is about maps: Map (the list with New… and Import…; the open map's name, Save, Save as…, Export… and Reset map), Objects (add, list, select), Environment (wind, air, light and ground, effects on drones, fields) and Seeds (current and saved). Maps and objects share one list (`worldListRender`): a tag, a name, a one-line summary, × at the end, the open or selected one marked. The right panel is about the selected object: Transform (name, position, rotation, size), Collision (solid shape, boxes) and Animation (motion, preview, activation, sounds). What acts on the view itself (Move & rotate, Scale, Frame, Solid shape) is in the bar over it, beside the open map's name. Section headings are static markup and only their bodies (`.world-body`) are filled by script, so pins and the section row keep working. Opening Collision shows the solid shape; leaving Animation closes the animation editor.

On one column the selected object's panel comes first and the view stays in sight above the tabs.

## Design sidebar

Airframe holds the name, design actions and the airframe's parts (the electronics are in Computers), the frame first as a card like a part (shape, size, mass, centre of mass and attachment points; a click on the frame in Edit opens it); Tune holds body, steering, battery, controller tuning and flight physics. Keep existing field IDs and controller bindings when moving controls between tabs. Native design dialogs provide Save as (new copy), file import/export and saved-library management. The Add a part dialog groups the palette; after choosing a kind it closes before the existing attachment menu opens. Component editors are an accordion; attachment-tree folding is independent. The sticky design-history toolbar belongs to the sidebar and hides on Ground/AI. The viewport HUD/edit bar is unchanged.

## Computers sidebar and the 3D bench

The Computers tab manages the drone's electronics the way Airframe manages its parts: the Architecture's small picture (`js/architecture-ui.js`), then a list of rows (Boards, Power, Sensors, Other electronics, Wiring), each with a tag, a name and a one-line summary. Opening a row opens its settings under it (accordion, one at a time) and turns the 3D view to it; opening it again or Esc closes it. Things come onto the drone and off it in the Architecture's window only (`+ Add`, `Remove…`); a row's *In the architecture…* opens it there. `Library…` has the kinds of jobs, computers, sensors and setups, to change and to make. Boards, batteries, sensors and parts marked as electronics are listed here, not in Airframe: a rigid mass is electronics when its own *Electronics* switch says so, or by default when it is a battery, a board's body, has a draw or a camera, or is named like electronics (`partIsElec` in `js/bench3d.js`). Airframe shows one row linking to them.

Every row's settings follow one inspector layout (`dfacts`, `dsec`, `dfold`, `dissues` in `js/computers-ui.js`), always in this order: problems, only when there are some and only the part's own; a few key facts; the main action (Install, Connect, Edit physical properties); sections from what it is to how it's connected, what it does and where it sits; advanced settings folded; *In the architecture…* last. Each control exists once: a device's board is the select in its Connection section (its row's board, never a second picker), a job's computer is picked in the Architecture window only, the radio's board is a choice list, a board's view shows its wires and its own hardware (ESC signal, sensing, link, drivers, each folded) but not every device's settings, and a board's 5 V supply is set on the board, not on the battery. Hardware cards hosted in a section lose their frame and repeated title. Row summaries read "board · what matters" with pins named as on the board (GPIO 17, pin 10).

A board can have a body: a rigid mass that *is* the board (`c.boardId`, or one named like the board). The board's settings offer *Put it on the airframe* (a part of the board's size and weight) or a choice of an existing part, and show that part's own editor (mass, place, shape). A battery's and a sensor's settings likewise end with their part. What is particular to the part (its name, a camera's picture, a sensor's rate and noise, a draw) is always shown; its physical properties (where it sits and how it's turned, mass, size, shape, drag, centre of mass: fields marked `phys-f` in `compBody`) stay behind *Edit physical properties…*: that puts the exploded view back together and gives the part Edit's handles (arrows and squares move it, rings turn it), its fields in the list under them; *Done*, another row or Esc ends it.

With the tab open, the view shows the bench (`js/bench3d.js`): the design drawn level, as in Edit, its electronics pulled apart (an exploded view that separates stacked parts and keeps them clear of the hub) and the rest of the airframe faded. Boards are drawn as boards: the plate, the module or SoC, and the header pins where the board model (`js/board-pinouts.js`) puts them, the pins in use coloured as in the pinout drawings. A board with no part stands above the hub, dashed; the command module and off-drone supplies stand to the side. Opening a row closes in on it (a board from above, its pins in use labelled) and draws its wires; the Wiring row draws every wire from the pin it leaves to the part it reaches and lists them, grouped by board; hovering a listed wire picks it out in the view. Clicking a part or a wire in the view opens its row. Labels never overlap: the most important are placed first and the rest move or drop out. The wires come from the saved wiring (`benchWires`: pin claims, board links, power sources and consumers), so every wire shown is one the install guide asks for.

The bench only changes the view: a flight carries on under it (apps and programs keep running) and a pause stays a pause. Leaving the tab, *Fly* on the bar or *Back to flying* in the toolbar returns to the normal view; *Inspect in 3D* brings it back. The pinned toolbar holds the Formula editor and App manager dialogs, `+ Add`, and the Parts/Wiring switch. Keep existing hardware field IDs and validation callbacks when hosting them in a row's settings; each control has one DOM instance. The fixed command slot and last onboard microcontroller remain required by the current runtime model.

The Wiring row's settings also hold the command module's inputs and, folded, the board diagrams and the full connection list. The dedicated Formula editor searches titles first, then current code drafts and documentation, without changing the active formula while typing; Enter opens the first result. It shows one selected formula, with code and Apply first, concise compilation/size readouts and folded reference/activity/update help and independent drafts per drone. Unrelated undo/redo retains unapplied drafts; undoing the formula itself restores its applied source. Dialogs lock drone ownership and use native Escape/Close/focus behavior, with history buttons in the sticky header shared by design and install/export dialogs. Installer history resolves its current board after undo/redo and is disabled while preparing a board operation, connected or writing.

Run `node tools/test_computer_cards.cjs` for the electronics list and the bench (focus, wires, clicks in the view, board bodies), the Architecture (jobs moved, taken away, a setup saved), board/device/radio ownership, wiring and driver edits, deletion confirmation/history, actual export bytes, formula edits/drafts and desktop/phone themes. `LIVE_URL` checks the same workflows on deployment; `TEST_SCREENSHOTS` saves layout previews. Physical flashing remains covered separately by hardware testing.


## Ground sidebar

Received telemetry instruments (map, flight/horizon, battery trend and motors/tasks) form the first section. The command alert stays visible with its explanation folded. A keyboard-focusable Radio link card shows the link kinds and live uplink/telemetry quality bars; a native dialog holds configuration, measured values and channel readouts. Other drones retains its stable peer list/Ping and Talk/fleet-program buttons; Settings opens fleet phrase/channel and reference details. Link log and telemetry messages come last. Keep widget aging and stable log nodes intact.

Ground dialog instances survive radio resets, retain focus across body refreshes and lock selected-drone ownership. Radio/peer settings are saved map configuration outside design undo, so their headers provide Close only. `node tools/test_ground_cards.cjs` checks native controls, real telemetry and peers, fleet engagement, log controls/staleness, reset/selection/reload and desktop/phone themes; `LIVE_URL` targets deployment and `TEST_SCREENSHOTS` saves previews.
