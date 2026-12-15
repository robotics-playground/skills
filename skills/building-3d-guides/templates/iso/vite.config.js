import { existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { defineConfig, searchForWorkspaceRoot } from 'vite';

// Shared modules are imported as `@core/...`. A scaffolded project has them in ./src/core;
// inside the skill repository they live in ../core/src. This shell uses only the modules without three.js.
const local = fileURLToPath(new URL('./src/core', import.meta.url));
const core = existsSync(local) ? local : fileURLToPath(new URL('../core/src', import.meta.url));

export default defineConfig({
  // Relative asset paths, so the build also works from a sub-folder or as a Claude artifact.
  base: './',
  resolve: { alias: { '@core': core } },
  server: { fs: { allow: [searchForWorkspaceRoot(process.cwd()), core] } },
});
