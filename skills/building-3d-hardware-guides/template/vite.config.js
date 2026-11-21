import { defineConfig } from 'vite';

export default defineConfig({
  // Relative asset paths, so the build also works from a sub-folder or as a Claude artifact.
  base: './',
  // three.js alone is about 700 kB minified; one chunk is fine for a guide.
  build: { chunkSizeWarningLimit: 900 },
});
