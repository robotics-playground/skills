# Research a reference

Use when the user gives a reference (a site, a video, an X post) or when you need ideas for a new subject. Store everything in `docs/references/3d-guides/<slug>/` of the project (or the path the user names).

## Folder

```
<slug>/
  notes.md          archetype, layout, style tokens, 3D look, detail inventory, behaviour, copy / do not copy
  screenshots/      1440 px states (jpg)
  frames/           video frames; commit only the contact sheet
  x-posts.md        post text + useful comments (summaries)
  _raw/             not in git: videos, HTML/JS bundles, post JSON
```

Add `_raw/`, `*.mp4`, `**/frames/**/*.jpg` and `!**/frames/00-contact*.jpg` to the folder's `.gitignore`.

## Videos (YouTube, X)

```bash
yt-dlp -f "b[height<=1080]/bv*[height<=1080]+ba/b" --merge-output-format mp4 \
  --write-info-json --write-auto-subs --sub-langs "en.*" --convert-subs srt \
  -o "_raw/%(id)s.%(ext)s" "<url>"
```

- X videos download without login. The `.info.json` holds the post text and like count.
- Frames: 6 evenly spaced per video, `ffmpeg -ss <t> -i v.mp4 -frames:v 1 -vf "scale=960:-2,format=yuvj420p" -q:v 5 out.jpg`. Add `format=yuvj420p`, or the JPEG encoder fails.
- Contact sheet: scale frames to the same size, then `ffmpeg -framerate 1 -i t_%02d.png -vf tile=8x8 -frames:v 1 00-contact.jpg`. Read one sheet instead of 60 images.

## X posts and comments (Claude in Chrome, the user's logged-in session)

- Comments hold the real method: stack, prompts, what failed. Read them.
- In the post page, run a script that scrolls, clicks "Show more" buttons, and collects articles. Keep: the author's replies, the questions the author answered, replies with many likes. Replace the page body with the result and read it with `get_page_text` (the JS tool output is cut at about 1 000 characters).
- One or two posts per browser batch; more can time out.
- Find more posts: X search `from:<user> min_faves:500 since:<date>`.
- Write summaries and short quotes in `x-posts.md`, not dumps.

## Live sites (behaviour, not only looks)

- Chrome: click every control, hover lists, try keys, open settings and modals. Write what each does in `notes.md` § Behaviour.
- `playwright-cli` for screenshots: open, `resize 1440 900`, wait 5–18 s for WebGL, `screenshot --filename=…`. Some apps read the hash only on load: add `?r=1` before the hash.
- `curl` the HTML and the JS chunks into `_raw/`; search them for `toneMapping`, `RoomEnvironment`/`fromScene`, `MeshPhysicalMaterial` options, `clippingPlanes`, `InstancedMesh`, `ShaderMaterial`, route lists.

## Rules

- Copy patterns, never branding, art, text or code. Note the author's credit request if there is one.
- Record the date taken and the source URL in every `notes.md`.
