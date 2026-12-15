#!/usr/bin/env node
// Style boards (references/idea-preview.md, gate 1): the same tour view in every offered theme, one
// 1440 x 900 screenshot each, saved as docs/preview/style-<theme>.jpg. Needs `playwright-cli` on the PATH
// and a running dev or preview server.
//
//   npm run dev                      # or: npm run build && npm run preview
//   npm run style-boards -- --url http://localhost:5173/ [--query on=power,labels,dims,demo] [--themes a,b] [--out docs/preview] [--wait 3000]

import { execFileSync } from 'node:child_process';
import { mkdirSync, readFileSync } from 'node:fs';
import { resolve } from 'node:path';

const args = Object.fromEntries(process.argv.slice(2).join(' ').split('--').filter(Boolean).map((part) => {
  const [key, ...value] = part.trim().split(/\s+/);
  return [key, value.join(' ')];
}));
// Theme ids from src/theme.js (TOUR_THEMES), read as text: that module imports @core, which plain node cannot resolve.
const offered = JSON.parse(readFileSync(new URL('../src/theme.js', import.meta.url), 'utf8')
  .match(/TOUR_THEMES = (\[[^\]]*\])/)[1].replace(/'/g, '"'));
const url = new URL(args.url || 'http://localhost:5173/');
const query = new URLSearchParams(args.query || 'on=power,gripper,camera,led,labels,dims,hover,demo'); // demo running, labels and dims on
const themes = (args.themes ? args.themes.split(',') : offered).map((id) => id.trim());
const out = resolve(args.out || 'docs/preview');
const wait = Number(args.wait || 3000);
const session = '-s=style-boards';

const cli = (...parts) => execFileSync('playwright-cli', [session, ...parts], { encoding: 'utf8' });
const sleep = (ms) => new Promise((done) => setTimeout(done, ms));

async function waitFor(expression, seconds = 30) {
  for (let elapsed = 0; elapsed < seconds * 1000; elapsed += 250) {
    if (cli('eval', `() => Boolean(${expression})`, '--raw').trim() === 'true') return;
    await sleep(250);
  }
  throw new Error(`Timed out waiting for ${expression}`);
}

mkdirSync(out, { recursive: true });
const pageUrl = (theme) => {
  const target = new URL(url);
  for (const [key, value] of query) target.searchParams.set(key, value);
  target.searchParams.set('theme', theme);
  return target.href;
};

cli('open', pageUrl(themes[0]));
try {
  cli('resize', '1440', '900');
  for (const theme of themes) {
    cli('goto', pageUrl(theme));
    await waitFor(`document.querySelector('#loader.done') && document.documentElement.dataset.theme === '${theme}'`);
    await sleep(wait); // demo moving, mini views and panels filled
    const file = resolve(out, `style-${theme}.jpg`);
    cli('screenshot', `--filename=${file}`);
    const errors = cli('console', 'error').match(/Errors: (\d+)/)?.[1] ?? '?';
    console.log(`${theme.padEnd(18)} ${file}  (console errors: ${errors})`);
  }
} finally {
  cli('close');
}
