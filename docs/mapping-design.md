# Roz mapping design

Dec 14, 2026 · @Jon Hylands

Roz represents space as a multi-level graph of named rooms joined by exits, navigates inside rooms with egocentric pointers and landmarks, and avoids obstacles reactively without remembering them.

## Principles

A map is a graph, never a raster. Nodes are rooms (named areas) and edges are exits (doorways, stairs, openings) that move Roz from one room to another.

- **Planning is cheap:** route-finding is a graph search over a few dozen nodes, easy on a Pi Zero.
- **Drift matters less:** Roz needs to know he went through the doorway, not his coordinates. Legged odometry drifts badly, so this suits him.
- **Names come built in:** "go to the kitchen" is a direct query on the graph.
- **Obstacles are not mapped:** they are avoided reactively and forgotten.

Prior art in the same spirit: Kuipers' Spatial Semantic Hierarchy (places and paths, metric detail only where needed), MUD and text-adventure room/exit worlds, and insect navigation (path integration plus visual snapshots plus search when lost).

## Hierarchy

Rooms nest by scale: office, basement, house, neighbourhood, city, county, province, country. Roz is always in exactly one room at each level, so "where am I?" has an answer at every scale.

*Diagram: Roz is in one room at every level at once (containment hierarchy · 8 levels, with the basement's room graph)*

Exits at one level join sibling rooms. Planning runs at the highest level where start and goal differ (basement to kitchen at the house level), then each step is refined one level down, so every search stays small.

## Inside a room

Inside a room Roz knows where things are the way a person does: the doorway is "over there", a direction and an approximate distance he could point at. Three layers do the work:

1. **Pointers:** a bearing and rough distance to each known exit and landmark, updated as Roz moves from IK odometry and the BNO085 heading. Turning updates every bearing exactly; only distance estimates drift, and they only need to be rough.
2. **Landmarks:** recognising something with the OAK re-anchors the pointers, so drift never builds up for long. Close to a target, Roz stops using the pointer and steers by sight.
3. **Reactive avoidance:** obstacles are handled with a few seconds of memory (OAK depth ahead, side ToF beside), long enough to get round them. Nothing about obstacles is stored in the map.

If Roz doesn't know where the exit is, he wanders and searches until he finds it, then keeps it as a pointer.

## Exits as anchors

Pointers are egocentric, so they stop being true once Roz leaves. Each room therefore stores its contents relative to its exits: "from the hallway door: window ahead-right about 3 m, desk left about 2 m."

Passing through a known exit tells Roz exactly where he is: standing in that doorway, facing into the room. That restores every pointer in the room at once, and landmarks refine them from there. Exits are the most stable features in a room, which suits their role as anchors.

If Roz knows his starting room and detects every exit crossing, he can track his current room by bookkeeping alone. Recognising a room's appearance is the recovery path after a missed crossing or a reboot.

## Start-up and room recognition

On power-up Roz looks around, compares what he sees with the rooms he knows, and either recognises one or creates a new one.

1. **Prior:** the saved current room is the first guess.
2. **Look:** a scan plus OAK views from where he stands.
3. **Match in order:** the saved room first, then its neighbours, then every room.
4. **Decide:** a confident match sets the current room. A weak match keeps the top candidates as hypotheses while Roz moves and looks again. No match creates a new room.

New rooms start as provisional. A provisional room is confirmed as new only once Roz has seen enough of it, ideally after crossing one of its exits. Graph connectivity then exposes duplicates: if the provisional room's exit leads into the hallway at the same place a known room's exit does, the two are probably the same room. Roz records that as a suggested merge for review instead of quietly creating a duplicate.

### Being carried

If Roz is picked up and put down elsewhere (for example carried from the basement to the main floor), exit bookkeeping is no longer valid. He must notice, then relocalise.

- **Detecting lift and set-down today, with no new sensors:** the IMU sees motion that no gait command caused (being lifted, carried, set down), and the legs' present positions sag or spring back as weight comes off and goes back on. AX-12 load readings are too imprecise to rely on, so treat this as a best effort until foot sensors exist.
- **Foot contact sensors (planned):** make lift and set-down unambiguous, and help the gait (ground contact, uneven floors).
- **Floor change:** a barometer can tell a change of floor (about 0.35 hPa per 3 m), strong evidence for "carried upstairs". The old head had a BMP280; the BNO085 has none.
- **After set-down:** mark the current room unknown, keep the pre-lift room and its floor as context, then run the start-up recognition (scan and look) before moving.

## Scanner behaviour

The scanner (already in the Python code) shifts the head forward with body IK, turns it 45°, then sweeps slowly over 90° while reading the range sensors, giving a fan of distances around Roz. It takes a few seconds standing still, so it is used when Roz is confused, not continuously.

When to scan:

- **Stuck:** avoidance can't find a way round an obstacle, or escape keeps firing.
- **Lost:** pointer confidence is low, or landmarks disagree with each other.
- **New or unrecognised room:** on entry, or after a reboot.
- **At a doorway:** the natural pause to get bearings before entering.

What a scan gives:

- **Exit candidates:** a run of max-range readings with sharp edges on both sides looks like a doorway or opening. Its width says whether Roz fits; its edges give a bearing and distance, i.e. a pointer.
- **Heading correction:** a flat wall shows as a minimum distance with readings climbing either side. House walls meet at right angles, so a wall's direction fixes Roz's heading relative to the room and corrects BNO085 drift; two walls at 90° pin it fully.
- **Room signature:** wall distances, opening positions and room width form a compact fingerprint. Not unique alone, but a strong vote for room recognition alongside the OAK, and it works in the dark.

On the new hardware, the head sweep gives the two side ToF sensors a wide fan, and each OAK depth frame adds a dense strip of about 70° ahead, stitched across the sweep.

## Storage and representation

The map is small and changes rarely. It is stored as plain JSON, one file per room, so an update rewrites only the room that changed.

| Data | Size | Lives on |
| --- | --- | --- |
| Room files: exits, landmarks, names | A few KB each | Pi (working copy) and desktop (master, in git) |
| Fingerprints: scan profiles, small visual descriptors | A few MB in total | Pi and desktop; written once, never rewritten |
| Snapshots and full images | Large | Desktop only |
| High-rate control-cycle logs | Large, continuous | Streamed to the desktop at home; RAM ring buffer plus occasional summary when away |
| Live state: pointers, current room at each level | Tiny | Pi RAM; current room saved on change for reboot recovery |

Layout:

```
map/
  rooms/
    office.json
    hallway.json
    basement.json
    house.json
  sig/
    office-scan.npz
    lm-ceiling-light.npz
  state/
    current-room.json
```

Each room file holds its parent (the hierarchy is rebuilt from these on load), its exits and its landmarks. Landmarks are positioned relative to an exit (bearing, distance, uncertainty), so the exit-as-anchor model is in the file itself. An exit has the same id in both rooms it joins, and each room stores its own side of it, since the view from each side differs. A consistency check on load flags an exit that only one room knows about.

Example room file:

```json
{
  "id": "office",
  "name": "Office",
  "parent": "basement",
  "exits": [
    {"id": "office-hall-door", "to": "hallway", "type": "door", "width_mm": 760}
  ],
  "landmarks": [
    {"id": "lm-ceiling-light", "kind": "ceiling-light", "label": null,
     "stability": 0.95,
     "from_exit": {"exit": "office-hall-door", "bearing_deg": 20, "dist_mm": 2400, "sigma_mm": 400},
     "signature": "sig/lm-ceiling-light.npz"}
  ],
  "signature": {"scan": "sig/office-scan.npz", "visual": ["sig/office-v1.npz"]}
}
```

Writing safely on the SD card:

- **Rarely:** save a room only when it changes, batching several changes into one write.
- **Atomically:** write a temporary file, flush it, then rename it over the old one, so a power cut leaves the old or new room, never half of each. Keep the last few versions.
- **Clean shutdown:** most SD corruption comes from cutting power mid-write, so the Pi shutdown handshake in the new power-board firmware matters. A read-only root filesystem with a small data partition is the next step up.

Syncing: at home the desktop holds the master copy in git. Roz sends room changes as he makes them, and corrections from the web map view come back down. Away from home Roz works on his own copy and syncs when back on the home network.

## When things move

If someone moves the desk, Roz notices, finds where it went and updates the room, the way a person would. The method is majority voting among landmarks:

- **One landmark disagrees, the rest agree:** that landmark moved. Update its pointer and carry on.
- **Everything disagrees the same way:** Roz is mislocalized, not the room. Re-anchor Roz and leave the map alone.

Refinements:

- **Permanence:** each landmark carries a stability score. Things that have moved before count for less. Height is a strong first guess: ceiling-level and built-in features rarely move, things on the floor mid-room often do.
- **Missing vs hidden:** something not seen where expected may just be occluded. Conclude it moved only after looking properly or spotting it elsewhere.
- **Noticing as behaviour:** when something has changed, Roz pauses, turns his head toward it, studies it and updates. Mapping and character are the same feature here.

## Roz's viewpoint

Roz sees the world from a few inches off the floor, so his landmarks are his own, not borrowed human ones. A desk, to Roz, is a cluster of legs and a dark space underneath.

- **Floor-level structure:** baseboards, wall corners, door thresholds, carpet-to-tile edges, gaps under furniture, furniture legs.
- **The ceiling:** the head tilts up to 90°, so ceiling lights, window tops, ceiling corners and doorframe tops are visible and very stable. Looking up is Roz's way to get a firm fix, for example pausing in a doorway to glance at the ceiling.
- **Signatures vs names:** a landmark is whatever Roz actually sees (a visual signature from his height). "The desk" is a human label attached when he is taught. Standard object detectors are trained on human-height photos, so Roz's own labelled snapshots will work better.

## AprilTags as scaffolding

Roz must not depend on tags: they don't scale and don't exist in a new place. During development, a few tags on doorways at home serve only as an answer key:

- **Measuring accuracy:** compare Roz's natural-landmark estimates (which room, where the exit is, how far) against the tags.
- **Teaching data:** when a tagged doorway is visible, record how the doorway itself looks from Roz's height, as training examples for untagged doorways.
- **Debugging:** logs show exactly where the estimate drifted from the truth.

The OAK detects AprilTags on-camera, so they cost the Pi almost nothing. Take them down once natural recognition is good enough.

## Exit detection plan

Start with AprilTags on the basement doorways, then replace them step by step with natural detection, using the tags as the answer key throughout. All mapping work targets the next-gen hardware: tags are detected on the OAK-D Lite itself, not with the current robot's Pi camera.

**Stage 1: tags.** One tag on each side of every doorway, at Roz's eye height on the frame, facing into that room. The tag id encodes the exit and the side ("office-hall door, office side"). A sighting gives the exit's identity plus its bearing and distance, so a pointer comes straight from the tag. Crossing is inferred: Roz approaches the tag on the room A side, passes it, and is then in room B. Tag family 36h11 at about 6–8 cm is a reasonable starting size for detection at a metre or two.

**Stage 2: natural detection, checked against the tags.**

- **Crossing from the side ToF sensors:** a doorway is narrow, so passing through it gives a distinctive squeeze, with both side ranges suddenly short (the door jambs) while the front stays clear, then both opening up again. That is a cheap crossing detector with the sensors Roz already has.
- **Doorway candidates from scans:** a run of max-range readings with sharp edges, about doorway width (roughly 0.7–0.9 m).
- **Visual cues, later on the OAK:** vertical door-frame edges, the gap in the wall, a threshold strip or a change of floor type.

Every tag sighting is logged alongside the natural detectors' outputs, so each detector can be scored: did the squeeze fire at every tagged crossing, and only there?

**Stage 3: take the tags down** once the natural detectors match the tags reliably, and keep a few up for regression tests if wanted.

## Asking questions

Rooms are discovered, not asked about. Roz creates a room when he finds one, names it with his best descriptive guess (from the desktop's vision model, such as "probably kitchen"; a plain number like "Room 7" when the desktop is unavailable, upgraded to a guess later), and carries on. Jon reviews what Roz has found in the remote UI and renames rooms with real names, so naming needs no question at all. Each room keeps a permanent internal id; the name is only a label, so a rename never touches exits, files or references. Questions are kept for what review can't settle, and Roz asks only when he is genuinely unsure and the answer will stay useful for a long time.

- **Once per thing:** "What room is this?" the first time he enters a new space, never again.
- **Guess, then confirm:** "Is this the kitchen?" is a one-tap yes/no; aim for guesses good enough that most questions are confirmations.
- **Ask when someone is around:** otherwise queue the question with a snapshot from Roz's viewpoint and ask later.
- **Surprises, not routine:** ask about a landmark that changed, not every chair that moved.
- **Daily budget:** a few questions a day at most. Anything not needed now stays uncertain.

## Compute split

The Pi keeps everything that must work without the network; the home desktop (RTX 5080, on the local network) does slow, heavy thinking.

| Runs on | Work |
| --- | --- |
| Pi Zero 2 W | Walking, balance, reactive avoidance, pointer updates, exit detection, current-room bookkeeping, question queue |
| OAK-D Lite | Depth, on-camera detection, AprilTag detection during development |
| Desktop (RTX 5080) | Place recognition (visual fingerprints with models such as DINOv2 or CLIP), a local vision-language model to suggest room guesses, interpreting answers, simulation and gait training |

Roz degrades gracefully. With the desktop off or away from home, he still walks, still tracks rooms with the graph he has, and saves questions for later. Design is optimised for home, where Roz spends most of his time.

## Phone interface

The phone is always carried and always on the home network, so it is Roz's main channel for questions. Everything stays local.

- **ntfy, self-hosted on the desktop:** Roz sends a notification with a snapshot from his viewpoint and answer buttons ("Yes, kitchen" / "No") that report straight back to Roz.
- **Home web page, served from the desktop:** a question inbox for queued questions; a map view of the room graph by level, for renaming rooms, fixing exits and merging duplicates; and a live view of Roz's current room, pointers and camera.
- **Presence:** the phone appearing on the network tells Roz someone is home, a cheap signal that it's a good time to ask.

### Roz app

One responsive web app serves the phone, laptop and desktop: compact on the phone, full on a big screen. Installed to the phone's home screen it behaves like an app, with no app store. ntfy handles push notifications.

Architecture:

- **Pi:** exposes Roz's live state and commands (a WebSocket for telemetry and events, plain HTTP calls for commands).
- **Desktop:** hosts the full app and holds the map master, logs, snapshots and heavy processing.
- **Fallback:** when the desktop is off, the Pi serves a minimal version itself: status, stop, missions and questions.
- **Access:** home network only, with a simple token; never exposed to the internet. Away from home, use the onboard GUI or the URC.

| Screen | Phone | Desktop / laptop adds |
| --- | --- | --- |
| Status | Battery, wall or battery, current room at each level, current behaviour or mission | Live plots of servo load, temperature and IMU |
| Stop | Always-visible stop and torque-off button, also on the Pi fallback | Same |
| Missions | Start, stop and queue missions | Create and edit missions |
| Questions | Inbox with snapshots and quick answers | Bulk review, teaching landmarks |
| Map | Room graph by level, rename rooms | Full editing: exits, merging rooms, landmarks |
| Camera | Snapshot or low-rate live view from the OAK | Higher-rate view with detections overlaid |
| Logs | Recent events, filtered by level and subsystem | Full log replay with a timeline and plots |
| Troubleshoot | Servo table (responding, errors, temperature, voltage), re-scan bus, restart controller | Firmware updates, bus diagnostics, simulator |

### Map editor (desktop)

The desktop map view shows the graph directly: rooms as bubbles, exits as lines between them, and higher levels (basement, house) as containers around their rooms. Zooming out collapses rooms into their containers.

Direct manipulation:

- **Merge:** drag one room onto another; preview the combined landmarks and exits before confirming.
- **Set parent:** drag a room into a container.
- **Add or remove an exit:** draw or delete a line between rooms.
- **Split:** select a room and assign its snapshots and landmarks to two new rooms.
- **Inspect:** select a room to see its snapshots, scan profile, landmarks and name.
- **Suggested merges:** Roz's candidate duplicates appear as dashed lines, accepted or dismissed with one click.

Every edit is a git commit on the desktop's map copy, so undo is cheap. Graph libraries with nested (compound) nodes, such as Cytoscape.js, fit the containment hierarchy.

### URC mirror (away from home)

The URC Smart Watch talks to Roz over ESP-NOW through the ESP32 on the logic wall, which bridges to the Pi over UART. No WiFi network is needed. It mirrors the subset that suits a watch and a small radio link:

- **Stop and torque-off:** the most important function away from home.
- **Status:** battery, current room, current behaviour or mission, active faults.
- **Missions:** start and stop missions from a predefined list.
- **Questions:** text-only yes/no answers (no snapshots).
- **Alerts:** the last few warning-level events.

Not mirrored: map editing, log replay, camera.

Design rules:

- **One command layer:** the web app, the URC and the onboard GUI all use the same status and command messages on the Pi, so a feature is built once and each front end shows what fits it.
- **Message format:** the existing URC code (github.com/JonHylands/urc) already sends JSON packets over ESP-NOW, and its urc\_peer bridge forwards them to the robot as newline-delimited JSON over a 1 Mbaud UART. Keep that format and use the same JSON message set for the web app's WebSocket, so all three front ends share one schema. Keep each packet within the ESP-NOW frame limit (short keys, as the URC already does: rv, heading, nav, obstacle).
- **Reliable stop:** stop is idempotent and repeated until acknowledged.
- **Link loss:** a running mission continues if the watch drops out, but direct remote control stops on link loss.
- **Security:** pair with the watch's fixed MAC address (already done via secret.py) and add ESP-NOW encryption (a local master key on add\_peer, not set today), so no other device can command Roz.

Existing URC code to build on:

- **Roz screens already exist:** a mission chooser (Quick Trip, Wander) and a run window showing running/paused, timer, obstacles, navigator, target, position, heading, and robot and URC voltage. The run window is rover-style (metric position, waypoint target); for the graph map, show the current room chain, target room, next exit and its bearing and distance instead.
- **Onboard GUI reuse:** the URC hardware (Waveshare ESP32-S3 1.28" round touch LCD) uses the same GC9A01 display controller as the Seeed round display on Roz, and the first URC version ran on the Seeed display, so the windowing code already supports it. Differences noted in touch\_manager.py: the Seeed touch chip is not a CST816, sits at I2C address 0x2E (Waveshare: 0x15), and its interrupt needs IRQ\_FALLING (Waveshare: IRQ\_RISING). Pin assignments will follow the logic-wall ESP32's wiring.
- **Bridge:** urc\_peer is the starting point for the logic-wall ESP32 firmware, alongside its display and power-board duties.

## Target missions

Three missions define what the mapping work is for. Missions only set goals; the behaviour layers do the walking, avoiding and recovering.

| Mission | What it needs | Hardware |
| --- | --- | --- |
| Explore without getting stuck | Stuck detection and recovery, snag reflex, the scanner | Current robot |
| Map a new space | Exit detection, room recognition, provisional rooms, the room graph | Next-gen |
| Return to base | A base place in a known room, plus graph navigation | Next-gen |
| Find an object on the floor on this level | Object recognition from Roz's height, systematic search, reporting | Next-gen |

**Explore and map.** Exploring a room graph has a natural end: every exit Roz knows about but hasn't been through is a frontier. Roz goes to the nearest unexplored exit, crosses it, learns the new room (scan, look, find its exits) and repeats. The space is mapped when no unexplored exits remain.

**Return to base.** Base is a place inside a known room, such as a spot in the office. Getting to the room is a graph route; finding the spot uses that room's pointers and landmarks. A permanent marker at base (a tag on the wall behind it) is acceptable even though doorways shouldn't depend on tags, since base is one fixed place, like a charging dock's beacon. Later, base could be a dock that feeds the wall-power input, which the LTC4412 switchover already supports.

**Find an object.** "This level" is a container in the hierarchy (the main floor), so the search covers its rooms.

- **Search order:** where the object was last seen first, then the nearest rooms.
- **Within a room:** there is no metric coverage map, so Roz looks from each of the room's anchor points (exits and landmarks) with head sweeps, and records which ones he has looked from.
- **Viewpoint:** a few inches off the floor suits this mission: floor objects are seen side-on, including under furniture.
- **Report:** a phone notification with a snapshot, the room and a pointer, then return to base.
- **How to name the object:** start with a known target, a small orange cone, then widen in stages: (1) colour detection for the cone, which stands out against the pale vinyl floor; (2) a small custom detector for a few household objects, trained on the desktop GPU from snapshots Roz takes at his own height; (3) a general object detector running on the OAK, if it fits; (4) open-ended requests ("find my keys") by sending snapshots to the desktop's vision-language model.

## Open questions

- [ ] Landmark permanence: learned by observation, told by the user, or both?
- [ ] What a landmark is in practice: recognised objects, visual snapshots, or depth/shape signatures from Roz's height?
- [ ] Rooms without walls (open-plan spaces): virtual exits defined by the user, or boundaries Roz infers?
- [ ] Decided: new rooms are named with Roz's best guess and corrected on review.
- [ ] Containment: strictly one parent per room, or can a room (such as a staircase) belong to two?
- [ ] Exit detection: how Roz recognises a doorway and detects the moment of crossing it.
- [ ] Upper levels (neighbourhood, city, province): how far up the hierarchy Roz needs to go in practice.
- [ ] Decided: find-object starts with a small orange cone, then widens to more general objects and a generic detector on the OAK, capacity permitting.
