import { existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { defineConfig, searchForWorkspaceRoot } from 'vite';

// Shared modules are imported as `@core/...`. A scaffolded project has them in ./src/core;
// inside the skill repository they live in ../core/src.
const local = fileURLToPath(new URL('./src/core', import.meta.url));
const core = existsSync(local) ? local : fileURLToPath(new URL('../core/src', import.meta.url));

export default defineConfig({
  // Relative asset paths, so the build also works from a sub-folder or as a Claude artifact.
  base: './',
  resolve: {
    alias: { '@core': core },
    // Core files outside this folder must use this project's three.js, never a second copy.
    dedupe: ['three'],
  },
  server: { fs: { allow: [searchForWorkspaceRoot(process.cwd()), core] } },
  // three.js alone is about 700 kB minified; one chunk is fine for a dashboard.
  build: { chunkSizeWarningLimit: 900 },
});
