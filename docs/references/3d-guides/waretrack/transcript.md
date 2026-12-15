# Transcript: QtvvVMICqqE (auto captions)

[00:00:02] What if your warehouse software looked
[00:00:02] What if your warehouse software looked like a strategy game? This is Ware
[00:00:04] like a strategy game? This is Ware
[00:00:04] like a strategy game? This is Ware Track, a 3D warehouse management app
[00:00:07] Track, a 3D warehouse management app
[00:00:07] Track, a 3D warehouse management app built mostly with Claude Opus 5. 5. You
[00:00:11] built mostly with Claude Opus 5. 5. You
[00:00:11] built mostly with Claude Opus 5. 5. You click on any truck, dock, or shelf, and
[00:00:13] click on any truck, dock, or shelf, and
[00:00:13] click on any truck, dock, or shelf, and you instantly see its live status. In
[00:00:16] you instantly see its live status. In
[00:00:16] you instantly see its live status. In this video, I'll show you the exact
[00:00:18] this video, I'll show you the exact
[00:00:18] this video, I'll show you the exact prompts behind it, so you can build your
[00:00:20] prompts behind it, so you can build your
[00:00:20] prompts behind it, so you can build your own.
[00:00:22] own.
[00:00:22] own. Ware Track follows your operation in
[00:00:24] Ware Track follows your operation in
[00:00:24] Ware Track follows your operation in real time. It tracks stock levels and
[00:00:27] real time. It tracks stock levels and
[00:00:27] real time. It tracks stock levels and shipment timelines. It shows which docks
[00:00:30] shipment timelines. It shows which docks
[00:00:30] shipment timelines. It shows which docks are free, and it knows the status of
[00:00:32] are free, and it knows the status of
[00:00:32] are free, and it knows the status of every truck and forklift. It calculates
[00:00:35] every truck and forklift. It calculates
[00:00:35] every truck and forklift. It calculates on-time delivery KPIs, and it handles
[00:00:37] on-time delivery KPIs, and it handles
[00:00:37] on-time delivery KPIs, and it handles multiple warehouse sites in one place.
[00:00:40] multiple warehouse sites in one place.
[00:00:40] multiple warehouse sites in one place. And whatever you see in the 3D view, you
[00:00:42] And whatever you see in the 3D view, you
[00:00:42] And whatever you see in the 3D view, you can click it to explore its live status.
[00:00:46] can click it to explore its live status.
[00:00:46] can click it to explore its live status. The stack is surprisingly simple. Claude
[00:00:49] The stack is surprisingly simple. Claude
[00:00:49] The stack is surprisingly simple. Claude Opus 5 5 writes the code. React handles
[00:00:52] Opus 5 5 writes the code. React handles
[00:00:52] Opus 5 5 writes the code. React handles the interface, and React 3 Fiber renders
[00:00:55] the interface, and React 3 Fiber renders
[00:00:55] the interface, and React 3 Fiber renders the 3D scene. There's no Unity and no
[00:00:58] the 3D scene. There's no Unity and no
[00:00:58] the 3D scene. There's no Unity and no game engine. It all runs right in the
[00:01:00] game engine. It all runs right in the
[00:01:00] game engine. It all runs right in the browser.
[00:01:02] browser.
[00:01:02] browser. Here's the idea that makes all of this
[00:01:04] Here's the idea that makes all of this
[00:01:04] Here's the idea that makes all of this work. Under the hood, the data model is
[00:01:06] work. Under the hood, the data model is
[00:01:06] work. Under the hood, the data model is totally familiar. Sites, trucks, docks,
[00:01:09] totally familiar. Sites, trucks, docks,
[00:01:09] totally familiar. Sites, trucks, docks, inventory, and shipments. The 3D view is
[00:01:13] inventory, and shipments. The 3D view is
[00:01:13] inventory, and shipments. The 3D view is simply another way to look at that data.
[00:01:15] simply another way to look at that data.
[00:01:15] simply another way to look at that data. So, you can completely change the
[00:01:17] So, you can completely change the
[00:01:17] So, you can completely change the interface without ever touching the data
[00:01:19] interface without ever touching the data
[00:01:19] interface without ever touching the data structure underneath. And that's exactly
[00:01:21] structure underneath. And that's exactly
[00:01:21] structure underneath. And that's exactly why we built the data first.
[00:01:25] why we built the data first.
[00:01:25] why we built the data first. Before we start, here's the pattern
[00:01:27] Before we start, here's the pattern
[00:01:27] Before we start, here's the pattern behind every prompt in this video.
[00:01:29] behind every prompt in this video.
[00:01:29] behind every prompt in this video. First, context. Tell the model what
[00:01:31] First, context. Tell the model what
[00:01:31] First, context. Tell the model what you're building. Then the goal. Say
[00:01:33] you're building. Then the goal. Say
[00:01:34] you're building. Then the goal. Say exactly what you want right now. Then
[00:01:36] exactly what you want right now. Then
[00:01:36] exactly what you want right now. Then constraints. Name the tools and the
[00:01:38] constraints. Name the tools and the
[00:01:38] constraints. Name the tools and the rules. Then the output. Describe the
[00:01:40] rules. Then the output. Describe the
[00:01:40] rules. Then the output. Describe the files you expect. And finally, verify.
[00:01:44] files you expect. And finally, verify.
[00:01:44] files you expect. And finally, verify. Ask the model to check its own work.
[00:01:46] Ask the model to check its own work.
[00:01:46] Ask the model to check its own work. Stick to this pattern, and your results
[00:01:48] Stick to this pattern, and your results
[00:01:48] Stick to this pattern, and your results become far more consistent.
[00:01:51] become far more consistent.
[00:01:51] become far more consistent. Here's a trick that saves hours. Before
[00:01:54] Here's a trick that saves hours. Before
[00:01:54] Here's a trick that saves hours. Before you write any code, generate a concept
[00:01:56] you write any code, generate a concept
[00:01:56] you write any code, generate a concept image of your app. Paste a prompt like
[00:01:58] image of your app. Paste a prompt like
[00:01:58] image of your app. Paste a prompt like this into chat GPT or Gemini and they'll
[00:02:01] this into chat GPT or Gemini and they'll
[00:02:01] this into chat GPT or Gemini and they'll create the picture for you. Claude can't
[00:02:04] create the picture for you. Claude can't
[00:02:04] create the picture for you. Claude can't draw images, but it can build an HTML or
[00:02:07] draw images, but it can build an HTML or
[00:02:07] draw images, but it can build an HTML or SVG mock-up if you prefer. Then, attach
[00:02:11] SVG mock-up if you prefer. Then, attach
[00:02:11] SVG mock-up if you prefer. Then, attach the image to your first prompt for
[00:02:12] the image to your first prompt for
[00:02:12] the image to your first prompt for Claude code. Now the agent doesn't have
[00:02:15] Claude code. Now the agent doesn't have
[00:02:15] Claude code. Now the agent doesn't have to guess your vision. It can see the
[00:02:17] to guess your vision. It can see the
[00:02:17] to guess your vision. It can see the look, the layout, and the direction from
[00:02:19] look, the layout, and the direction from
[00:02:19] look, the layout, and the direction from the very first step.
[00:02:22] the very first step.
[00:02:22] the very first step. Prompt one, the data model. Notice that
[00:02:25] Prompt one, the data model. Notice that
[00:02:25] Prompt one, the data model. Notice that we attached the concept image and then
[00:02:27] we attached the concept image and then
[00:02:27] we attached the concept image and then we say, "No UI yet." Limiting the scope
[00:02:30] we say, "No UI yet." Limiting the scope
[00:02:30] we say, "No UI yet." Limiting the scope keeps the model focused. We name
[00:02:32] keeps the model focused. We name
[00:02:32] keeps the model focused. We name TypeScript. We list every entity and we
[00:02:35] TypeScript. We list every entity and we
[00:02:35] TypeScript. We list every entity and we give exact numbers for the seed data
[00:02:38] give exact numbers for the seed data
[00:02:38] give exact numbers for the seed data because specific numbers beat vague
[00:02:40] because specific numbers beat vague
[00:02:40] because specific numbers beat vague words like realistic. And the last line
[00:02:42] words like realistic. And the last line
[00:02:42] words like realistic. And the last line asks for a short explanation so you can
[00:02:45] asks for a short explanation so you can
[00:02:45] asks for a short explanation so you can check that the model understood the
[00:02:47] check that the model understood the
[00:02:47] check that the model understood the structure before you move on.
[00:02:50] structure before you move on.
[00:02:50] structure before you move on. Prompt two, the 3D scene. We tell the
[00:02:52] Prompt two, the 3D scene. We tell the
[00:02:52] Prompt two, the 3D scene. We tell the model to use the existing data so the
[00:02:55] model to use the existing data so the
[00:02:55] model to use the existing data so the scene is generated from the data and not
[00:02:58] scene is generated from the data and not
[00:02:58] scene is generated from the data and not hard-coded. Then we describe the camera
[00:03:00] hard-coded. Then we describe the camera
[00:03:00] hard-coded. Then we describe the camera the way a game designer would. Isometric
[00:03:03] the way a game designer would. Isometric
[00:03:03] the way a game designer would. Isometric angle, drag to pan, wheel to zoom, and
[00:03:06] angle, drag to pan, wheel to zoom, and
[00:03:06] angle, drag to pan, wheel to zoom, and limits. That one paragraph is what gives
[00:03:09] limits. That one paragraph is what gives
[00:03:09] limits. That one paragraph is what gives Wear Track It strategy game feel. And
[00:03:11] Wear Track It strategy game feel. And
[00:03:11] Wear Track It strategy game feel. And the final rule, do not change the data
[00:03:14] the final rule, do not change the data
[00:03:14] the final rule, do not change the data files, protects everything you've
[00:03:16] files, protects everything you've
[00:03:16] files, protects everything you've already finished.
[00:03:18] already finished.
[00:03:18] already finished. Prompt three, click to inspect. Here we
[00:03:21] Prompt three, click to inspect. Here we
[00:03:21] Prompt three, click to inspect. Here we describe the interaction from the user's
[00:03:23] describe the interaction from the user's
[00:03:23] describe the interaction from the user's point of view. Click, highlight, open a
[00:03:26] point of view. Click, highlight, open a
[00:03:26] point of view. Click, highlight, open a panel. We also choose the state library,
[00:03:29] panel. We also choose the state library,
[00:03:29] panel. We also choose the state library, Zustand, and we simulate live updates
[00:03:32] Zustand, and we simulate live updates
[00:03:32] Zustand, and we simulate live updates every 2 seconds. And look at the quality
[00:03:34] every 2 seconds. And look at the quality
[00:03:34] every 2 seconds. And look at the quality rule at the end. Keep the scene
[00:03:36] rule at the end. Keep the scene
[00:03:36] rule at the end. Keep the scene components free of business logic.
[00:03:39] components free of business logic.
[00:03:39] components free of business logic. Architecture rules like this keep your
[00:03:41] Architecture rules like this keep your
[00:03:41] Architecture rules like this keep your project clean as it grows.
[00:03:44] project clean as it grows.
[00:03:44] project clean as it grows. Prompt four, KPI, multiple sites, and
[00:03:47] Prompt four, KPI, multiple sites, and
[00:03:47] Prompt four, KPI, multiple sites, and filters. The most important phrase here
[00:03:49] filters. The most important phrase here
[00:03:49] filters. The most important phrase here is, "All computed from the data store."
[00:03:52] is, "All computed from the data store."
[00:03:52] is, "All computed from the data store." It tells the model that numbers should
[00:03:54] It tells the model that numbers should
[00:03:54] It tells the model that numbers should never be typed in by hand. Then we
[00:03:56] never be typed in by hand. Then we
[00:03:56] never be typed in by hand. Then we describe the style in a single sentence.
[00:03:59] describe the style in a single sentence.
[00:03:59] describe the style in a single sentence. A dark industrial theme with amber
[00:04:01] A dark industrial theme with amber
[00:04:01] A dark industrial theme with amber accents. Short style directions almost
[00:04:04] accents. Short style directions almost
[00:04:04] accents. Short style directions almost always work better than long ones.
[00:04:08] always work better than long ones.
[00:04:08] always work better than long ones. Prompt five, review and polish. Ask the
[00:04:10] Prompt five, review and polish. Ask the
[00:04:10] Prompt five, review and polish. Ask the model to act like a senior engineer and
[00:04:13] model to act like a senior engineer and
[00:04:13] model to act like a senior engineer and review its own work. Give it a
[00:04:15] review its own work. Give it a
[00:04:15] review its own work. Give it a measurable target like 60 frames per
[00:04:17] measurable target like 60 frames per
[00:04:17] measurable target like 60 frames per second. Then make it run the build and
[00:04:19] second. Then make it run the build and
[00:04:19] second. Then make it run the build and the type check so it proves that
[00:04:21] the type check so it proves that
[00:04:21] the type check so it proves that everything works and finish with a
[00:04:23] everything works and finish with a
[00:04:23] everything works and finish with a boundary. Do not add new features.
[00:04:27] boundary. Do not add new features.
[00:04:27] boundary. Do not add new features. Now when something goes wrong, and it
[00:04:29] Now when something goes wrong, and it
[00:04:29] Now when something goes wrong, and it will, follow five simple habits. Paste
[00:04:32] will, follow five simple habits. Paste
[00:04:32] will, follow five simple habits. Paste the exact error message. Say what you
[00:04:34] the exact error message. Say what you
[00:04:34] the exact error message. Say what you expected to happen. Change one thing at
[00:04:37] expected to happen. Change one thing at
[00:04:37] expected to happen. Change one thing at a time. Ask for the cause first and the
[00:04:39] a time. Ask for the cause first and the
[00:04:39] a time. Ask for the cause first and the fix second. And commit after every
[00:04:41] fix second. And commit after every
[00:04:42] fix second. And commit after every working step so you can always go back.
[00:04:44] working step so you can always go back.
[00:04:44] working step so you can always go back. Iteration isn't failure. It's the
[00:04:46] Iteration isn't failure. It's the
[00:04:46] Iteration isn't failure. It's the method.
[00:04:48] method.
[00:04:48] method. So that's the whole recipe. Build the
[00:04:51] So that's the whole recipe. Build the
[00:04:51] So that's the whole recipe. Build the data first, write clear prompts with
[00:04:53] data first, write clear prompts with
[00:04:53] data first, write clear prompts with context, goal, constraints, output, and
[00:04:56] context, goal, constraints, output, and
[00:04:56] context, goal, constraints, output, and verification. And work in small steps.
[00:04:59] verification. And work in small steps.
[00:04:59] verification. And work in small steps. Industrial software can feel a lot more
[00:05:01] Industrial software can feel a lot more
[00:05:01] Industrial software can feel a lot more interactive than a spreadsheet. So go
[00:05:04] interactive than a spreadsheet. So go
[00:05:04] interactive than a spreadsheet. So go and build yours. If this video helped,
[00:05:06] and build yours. If this video helped,
[00:05:06] and build yours. If this video helped, give it a like, subscribe, and tell me
[00:05:09] give it a like, subscribe, and tell me
[00:05:09] give it a like, subscribe, and tell me in the comments what you'd like to build
[00:05:10] in the comments what you'd like to build
[00:05:11] in the comments what you'd like to build next.
