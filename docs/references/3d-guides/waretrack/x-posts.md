# WareTrack / Warehouse Digital Twin: X post and comments

- Original post: https://x.com/DilumSanjaya/status/2106426962738880879 (Dilum Sanjaya, 2026-10-03, about 25K likes)
- Post text: "Industrial software doesn't have to feel like industrial software. Manage warehouses like you're playing a strategy game. Built with Opus 5.5"
- Video: same app as YouTube `Cv5RSFlfPSM` (72 s). Copy in `../dilum-lab/_raw/videos/02_*.mp4` (not in git).
- The pasted "Jon Karanezi" prompt (`prompt.md`) is a third-party re-creation prompt for this app. The YouTube tutorial `QtvvVMICqqE` is a second re-creation guide (5 prompts, see `video-descriptions.md`).
- Crawled 2026-12-15, 131 replies read. Summary below; quotes kept short.

## Facts from the author (his own replies)

- **Stack**: React + React Three Fiber (R3F) for the 3D parts. Recommends React (better Next.js) over vanilla JS for AI-built apps: vanilla code from AI "tends to become harder to manage", models duplicate functions and ship too much code. R3F scene does not get SSR; work around it for load speed.
- **Assets**: "all the assets are generated with code". No GLB models, no textures from outside. Every truck, forklift, rack is procedural geometry.
- **Data**: pure simulation (no live GPS). Data model is like a normal spreadsheet-based React app (sites, trucks, docks, inventory, shipments). The 3D view is only one view: "you can just swap out the components that display the data".
- **Style method**: "having some idea of the aesthetic you want first". A plain "make a nice-looking game" request falls back to a generic "Roblox-ish" look. Reference games you like, then tweak to your own direction.
- **Polish**: "It is just Opus. I just do a lot of nitpicking and tweaking until everything feels right."
- **Idea source**: borrow mechanics from strategy games (Age of Empires, Total War map, Cities Skylines feel) for industrial software.
- **Credit**: the author asks people who copy the style to credit him on every post. We copy patterns only, not his art.
- Planned feature asked by users: show what is inside a truck / container (container-loading view).

## Useful ideas from other replies

- Flat materials without shadows may run better on phones (Ryan Sael). Note for a "low-power" quality toggle.
- Container-loading visual for packaging / trade: show pallets inside a 40 ft high-cube container.
- Wearable trackers on workers mapped to warehouse positions (hardware is the hard part).
- Day/night cycle requested for tycoon-style scenes.

## Criticism to design for

- Real ops people want facts fast: "When a pallet goes missing at 3am, nobody wants a minimap" (Doc Bolt). Keep a plain table / search path to every fact; 3D is an extra view, not the only view.
- Visual glitches and training cost (Tom). Keep the UI predictable; selection and panels must never depend on the animation.
- Old office PCs cannot render it. Provide a low-quality mode (no shadows, instancing, fewer actors).
- HMI standard ANSI/ISA-101 prefers calm, grey, alarm-only colour for real process control. A tour/playground is fine; a real control screen is not this style.
