# Publish as a Claude artifact

This gives the user a private share link. Tested with a 3.7 MB guide of 52 files.

1. `vite.config.js` has `base: './'` (template default), so asset paths are relative.
2. Run `npm run export-artifact` (`vite build && node tools/export-artifact.mjs dist`). The script:
   - writes `dist/page.html`: `index.html` without `<!doctype>`, `<html>`, `<head>`, `<body>`, charset and viewport meta. The host adds its own skeleton. `<title>` must stay in the first 8 KB;
   - writes `<model>.glb.b64.txt` for every `.glb`. The host refuses `.glb`, also with `contentType: model/gltf-binary`;
   - prints the `files` list and names any file type the host does not serve.
3. The template model loader tries the `.glb` first (local dev). If that fails, it fetches the `.b64.txt` and parses it with `GLTFLoader.parseAsync`.
4. Publish with the Artifact tool: `file_path: dist/page.html`, `root: dist`, `files: <printed list>`, an `icon`, and a one-sentence `description`. Publish the same `file_path` again to keep the URL.
5. These work without change: same-origin JS, CSS and `@fontsource` fonts; the meshopt WASM decoder; `localStorage` inside try/catch; `#lesson-id` hash routes (do not use `settings`, `sidebar`, `customize`, `upgrade`, `downloads`, `comment-*`).
6. Verify: open the artifact URL in Chrome, open the machine lesson, read the console.
7. Tell the user that the artifact is private, and that a third-party CAD model inside it needs a licence check before sharing.
