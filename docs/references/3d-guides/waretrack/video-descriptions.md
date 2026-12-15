# WareTrack videos: titles and descriptions (copied from YouTube)

## Claude Opus 5.5 Built a 3D Warehouse App That Looks Like a Game

- URL: https://www.youtube.com/watch?v=Cv5RSFlfPSM
- Channel: o0o0o0o
- Upload date: 20261005
- Duration: 72 s

```
Build WareTrack yourself: watch the step-by-step tutorial and get the exact Claude prompts → https://www.youtube.com/watch?v=QtvvVMICqqE

Claude Opus 5.5 helped build WareTrack, a 3D warehouse management app that looks like a strategy game.

WareTrack tracks warehouse operations in real time, including:
• Stock levels
• Shipment timelines
• Dock availability
• Truck and forklift status
• On-time delivery KPIs
• Multiple warehouse sites

Click any object in the 3D view to explore its live status.

Built primarily with Claude Opus 5.5, React, and React Three Fiber—no Unity or game engine.

Under the hood, the data model is familiar: sites, trucks, docks, inventory, and shipments. The 3D view is simply another way to visualize that data, so you can change the interface without changing the underlying data structure.

Industrial software can feel a lot more interactive than a spreadsheet.

#Claude #React #ReactThreeFiber #WarehouseManagement #3D
```

## Claude Opus 5.5 Built a 3D Warehouse App That Looks Like a Game: The Exact Prompts

- URL: https://www.youtube.com/watch?v=QtvvVMICqqE
- Channel: o0o0o0o
- Upload date: 20261008
- Duration: 313 s

```
See how the finished app looks: https://www.youtube.com/watch?v=Cv5RSFlfPSM

Build WareTrack, a 3D warehouse management app that looks like a strategy game, using Claude Opus 5.5, React and React Three Fiber. No Unity. No game engine. In this step-by-step tutorial you get the exact prompts, why each one works, and a repeatable pattern you can reuse for any app you build with AI.

WareTrack tracks stock levels, shipment timelines, dock availability, truck and forklift status, on-time delivery KPIs and multiple warehouse sites. Click any object in the 3D view to explore its live status.

CHAPTERS
0:00 Intro: a warehouse app that looks like a game
0:22 What WareTrack tracks
0:46 The tech stack
1:01 The key idea: data first, 3D is just a view
1:24 Anatomy of a perfect prompt
1:51 Step 0: generate a concept image first
2:22 Prompt 1: The data model
2:49 Prompt 2: The 3D scene
3:18 Prompt 3: Click to inspect
3:43 Prompt 4: KPIs, sites and filters
4:07 Prompt 5: Review and polish
4:26 What to do when something goes wrong
4:48 Build your own

THE PERFECT PROMPT PATTERN
Context: tell the model what you are building.
Goal: say exactly what you want right now.
Constraints: name the tools and the rules.
Output: describe the files you expect.
Verify: ask the model to check its own work.

STEP 0: CONCEPT IMAGE (use ChatGPT or Gemini, then attach the image to your first prompt)
Create a concept image of a 3D warehouse management app that looks like a real-time strategy game. Isometric camera, low-poly warehouse with loading docks, trucks, forklifts and shelving. Dark industrial UI with amber accents. A side panel with live status for the selected truck, and a top bar with KPI cards. 16:9, clean, polished, like a game screenshot.

PROMPT 1: DATA MODEL
I am building WareTrack, a warehouse management app. The attached image shows the target look and feel. First, design only the data layer. No UI yet. Use TypeScript. Define types for Site, Dock, Truck, Forklift, InventoryItem and Shipment, with clear relations between them. Create realistic seed data: 3 sites, 6 docks per site, 12 trucks, 8 forklifts, 40 inventory items and 25 shipments with ETAs. Put it in src/data/. Then explain the model in five lines.

PROMPT 2: 3D SCENE
Using the existing data model and the attached concept image, build a 3D warehouse scene with React Three Fiber and drei. Render docks, trucks, forklifts and shelving as simple low-poly shapes, positioned from the data. Use a strategy-game camera: isometric angle, pan with mouse drag, zoom with the wheel, and limits so the user cannot leave the map. Add soft shadows and a clean grid floor. Do not change the data files.

PROMPT 3: CLICK TO INSPECT
Make every object clickable. On click, highlight the object with an outline and open a side panel showing its live status: name, state, current shipment, and the last update time. Simulate live updates every 2 seconds by changing truck and forklift states in a store. Use Zustand. The panel must update without reloading the scene. Keep the scene components free of business logic.

PROMPT 4: KPIs, SITES AND FILTERS
Add a top bar with a site selector. Switching the site moves the camera smoothly to that warehouse. Add a KPI panel: on-time delivery rate, docks in use, active trucks, and low-stock alerts, all computed from the data store. Add filters to show only delayed shipments, or only trucks of a chosen status. Use a dark industrial theme with amber accents.

PROMPT 5: REVIEW AND POLISH
Review the whole project like a senior engineer. 1. List bugs, performance problems and unused code. 2. Use instancing if there are many repeated meshes. 3. Make sure the app runs smoothly at 60 FPS. 4. Fix what you find, then run the build and the type check, and show me the results. Do not add new features.

WHEN SOMETHING GOES WRONG
Paste the exact error message. Say what you expected to happen. Change one thing at a time. Ask for the cause, then the fix. Commit after every working step.

If this tutorial helped, like the video, subscribe for more AI building tutorials, and tell me in the comments what you want to build next.

#ClaudeOpus #ReactThreeFiber #AITutorial #PromptEngineering #Claude
```

