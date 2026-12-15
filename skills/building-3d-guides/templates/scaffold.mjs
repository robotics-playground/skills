#!/usr/bin/env node
// Make a standalone project from one shell:
//   node templates/scaffold.mjs <lesson|world|tour> <dest-dir>
// Copies the shell (without node_modules, dist and other local output) and copies core/src into
// <dest>/src/core. The shell's vite.config.js then resolves `@core/...` to ./src/core.
// Afterwards: cd <dest> && npm install && npm test && npm run build
import { cpSync, existsSync, readdirSync, statSync } from 'node:fs';
import { basename, dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const SHELLS = readdirSync(here).filter((name) => name !== 'core' && existsSync(join(here, name, 'package.json')));
const SKIP = new Set(['node_modules', 'dist', '.playwright-cli', '.vite', 'coverage', '.DS_Store']);

const [shell, target] = process.argv.slice(2);
if (!shell || !target) {
  console.error(`usage: node scaffold.mjs <${SHELLS.join('|')}> <dest-dir>`);
  process.exit(1);
}
if (!SHELLS.includes(shell)) {
  console.error(`Unknown shell "${shell}". Shells here: ${SHELLS.join(', ')}`);
  process.exit(1);
}
const dest = resolve(target);
if (existsSync(dest) && readdirSync(dest).length > 0) {
  console.error(`${dest} exists and is not empty. Pick a new folder.`);
  process.exit(1);
}

const filter = (source) => !SKIP.has(basename(source));
cpSync(join(here, shell), dest, { recursive: true, filter });
cpSync(join(here, 'core', 'src'), join(dest, 'src', 'core'), { recursive: true, filter });

const count = (directory) => readdirSync(directory).reduce((total, name) => {
  const path = join(directory, name);
  return total + (statSync(path).isDirectory() ? count(path) : 1);
}, 0);
console.log(`Scaffolded the ${shell} shell into ${dest} (${count(dest)} files, core in src/core).`);
console.log(`Next: cd ${target} && npm install && npm test && npm run dev`);
