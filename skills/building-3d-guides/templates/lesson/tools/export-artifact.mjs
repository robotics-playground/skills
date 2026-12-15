// Prepare a Vite build (dist/) for publishing as a Claude artifact.
// Run after `npm run build`: node export-artifact.mjs <dist directory>
// Writes <dist>/page.html and a .b64.txt copy of every .glb, then prints the `files` list for the Artifact tool.
import { readFile, writeFile, readdir } from 'node:fs/promises';
import { join, relative, extname } from 'node:path';

// Extensions the artifact host serves; anything else is refused at publish time.
const SERVED = new Set(['.html', '.css', '.js', '.mjs', '.wasm', '.json', '.map', '.txt', '.md', '.csv', '.xml',
  '.svg', '.png', '.jpg', '.jpeg', '.gif', '.webp', '.avif', '.ico', '.woff', '.woff2', '.ttf', '.otf',
  '.mp3', '.wav', '.ogg', '.mp4', '.webm', '.pdf']);
// The host wraps the page in its own document skeleton with charset and viewport meta.
const WRAPPER = /^\s*(<!doctype html>|<html[^>]*>|<\/?head>|<\/?body>|<\/html>|<meta charset[^>]*>|<meta name="viewport"[^>]*>)\s*$/i;

const dist = process.argv[2];
if (!dist) throw new Error('usage: node export-artifact.mjs <dist directory>');

const index = await readFile(join(dist, 'index.html'), 'utf8');
await writeFile(join(dist, 'page.html'), index.split('\n').filter((line) => !WRAPPER.test(line)).join('\n'));

async function walk(directory) {
  const entries = await readdir(directory, { withFileTypes: true });
  const nested = await Promise.all(entries.map((entry) => {
    const path = join(directory, entry.name);
    return entry.isDirectory() ? walk(path) : [path];
  }));
  return nested.flat();
}

const files = [];
const refused = [];
for (const path of await walk(dist)) {
  const published = relative(dist, path).replaceAll('\\', '/');
  if (published === 'index.html' || published === 'page.html' || published.endsWith('.b64.txt')) continue;
  if (extname(path) === '.glb') {
    await writeFile(`${path}.b64.txt`, (await readFile(path)).toString('base64'));
    files.push({ path: `${published}.b64.txt` });
  } else if (SERVED.has(extname(path).toLowerCase())) {
    files.push({ path: published });
  } else {
    refused.push(published);
  }
}

console.log(JSON.stringify(files));
if (refused.length) console.error(`Not served by the artifact host, left out: ${refused.join(', ')}`);
