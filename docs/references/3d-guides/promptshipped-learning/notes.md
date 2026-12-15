# PromptShipped: learning apps built with Claude (index + extra references)

- Source: https://www.promptshipped.com/topics/learning?in=claude (34 Claude apps of 118 learning apps), maker page https://www.promptshipped.com/maker/dilumsanjaya (8 apps). Author's own list of learning apps: https://dilum.dev/primers.
- Taken 2026-12-15. `screenshots/<app>-1440.jpg` (first screen after 12 s), `screenshots/00-contact-sheet.jpg` (all 13 in one image, order below). `frames/<postid>_N.jpg`: 6 frames from each of 13 Dilum app videos. Videos in `_raw/videos/` (not in git). Post list: `dilum-recent-posts.md`. Comments: `x-posts.md`.

Contact-sheet order (4 × 4): electronics-101, holypolygons, learn-arduino, learn-esp32 / mushroomworld, ocean-currents, sael-lens, sael-parking / sael-tokamak, solarise-universe, techartist-breathing, techartist-energy-book / techartist-f1.

## Studied in depth (own folders)

| App | Maker | Folder |
|---|---|---|
| RoverKit | Dilum Sanjaya | `../roverkit` |
| ER-6 Terrain Explorer | Dilum Sanjaya | `../er6-fable-rover` |
| Spark to Wheels | Dilum Sanjaya | `../spark-to-wheels` |
| Algo Lab | Dilum Sanjaya | `../algo-lab` |
| Backcountry 101 | Dilum Sanjaya | `../backcountry-101` |

## Extra references (screenshot + one-line note)

| App | URL | What to learn |
|---|---|---|
| Electronics 101 (Dilum) | https://electronics-101-six.vercel.app/ | Same shell as Learn Arduino: cream page, left icon rail, lesson strip, tabs Overview / Components / Circuit / Maths. Live circuit (switch toggles, bulb glows, current dots). Versions with and without breadboard. 68 lessons. |
| Learn Arduino (Dilum) | https://learn-arduino-red.vercel.app/ | Origin of our current template style: board with callout cards, Try-it code panel with Run + serial monitor, lesson strip with thumbnails, progress card. 14K likes. |
| Learn ESP32 (Dilum) | https://learn-esp32.vercel.app/ | Same shell, orange accent instead of teal; board-specific callouts. |
| How It's Wired (Dilum) | https://how-its-wired.vercel.app/ | Home electricity, 37 lessons. **Settings set the mains supply (100–240 V, 50/60 Hz) and every lesson's numbers, formulas and 3D update.** (Not screenshotted.) |
| Plane of focus (Ryan Sael) | https://sael.net/plane-of-focus | Dark cinematic product cutaway: lens taken apart, assembled ↔ exploded toggle, focus ring drag, glowing focus sheet, WebXR. |
| Tokamak (Ryan Sael) | https://sael.net/tokamak/ | Dark sci-fi lab: sliders for field/current/heating with live readouts; failure modes play in slow motion. |
| Learn to Park (Ryan Sael) | https://sael.net/parking/ | Step list + 3D car with steering-angle overlays, common-mistake callouts, Practice mode, seat/above/behind cameras. |
| Every Joule (techartist) | https://iamtechartist.com/every-joule/ | **3D ink-drawing style** (pencil hatching on white, lifts off a book page); energy flows as glowing colour. |
| F1 2026 / Breathing (techartist) | https://iamtechartist.com/f1-2026/ , /breathing-and-respiration/ | Entry screen with sound on/off; guided "rooms" with hands-on step + 2 check questions; glass-body x-ray. |
| Mushroom World | https://mushroomworld.vercel.app/ | Eye-height camera (ladybug → bird), 80 stops, notebook of finds, night/ambience modes, safety disclaimer card. |
| Biggest in the Universe (solarise) | https://solarise.dev/apps/biggest-in-the-universe/ | Scroll-driven scale tour: one object per stop with fact cards and a size ruler; arrow keys/scroll. |
| Ocean Currents (zkevinbai) | https://zkevinbai.com/apps/ocean-currents | Data globe with 65 k particle drifters, layer switch, time speed; list of named currents. |
| Holy Polygons | https://holypolygons.com/ | Pop-up book metaphor: narrated film then explorable 3D scene; candle-lit realistic lighting. |
| Petronas build replay (RavinRau) | claude.ai artifact | Diorama from map data with day/night and a crane replaying construction (timeline tour pattern). |

## Patterns across these apps

- **Shell families**: (a) lesson shell: icon rail + stage + tabbed panel + lesson strip (Dilum hardware apps); (b) full-bleed scene + floating glass panels (sael.net, warehouse); (c) drawing sheet (ER-6); (d) scroll/step tour (solarise, techartist rooms); (e) iso-SVG course (Algo Lab).
- **Global settings that change content** (mains voltage, board UNO/ESP32, gravity): one setting, every lesson recomputes.
- **Exploded / assembled toggle** and **x-ray / glass** are in most hardware/product apps.
- **Entry screen with sound choice** for narrated/ambient experiences.
- **21 languages** is normal for Dilum apps: text in per-language chunks, lazy-loaded.
- Hosting: static Vite apps on Vercel, no backend; progress in `localStorage`.
