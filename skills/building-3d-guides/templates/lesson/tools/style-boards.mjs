#!/usr/bin/env node
// Style boards (references/idea-preview.md, gate 1): the same lesson view in every offered theme, one
// 1440 x 900 screenshot each, saved as docs/preview/style-<theme>.jpg. Needs `playwright-cli` on the PATH
// and a running dev or preview server.
//
//   npm run dev                      # or: npm run build && npm run preview
//   npm run style-boards -- --url http://localhost:5173/ [--lesson board] [--step 99] [--themes a,b] [--out docs/preview] [--wait 3500]

import { execFileSync } from 'node:child_process';
import { mkdirSync } from 'node:fs';
import { resolve } from 'node:path';
import { GUIDE } from '../src/data/guide.js';

const args = Object.fromEntries(process.argv.slice(2).join(' ').split('--').filter(Boolean).map((part) => {
  const [key, ...value] = part.trim().split(/\s+/);
  return [key, value.join(' ')];
}));
const url = new URL(args.url || 'http://localhost:5173/');
const lesson = args.lesson || 'board';
const step = args.step || '99'; // clamped to the last step: the whole build is on screen
const themes = (args.themes ? args.themes.split(',') : GUIDE.themes?.length ? GUIDE.themes : [GUIDE.theme]).map((id) => id.trim());
const out = resolve(args.out || 'docs/preview');
const wait = Number(args.wait || 3500);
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
  target.searchParams.set('theme', theme);
  target.hash = `${lesson}&step=${step}`;
  return target.href;
};

cli('open', pageUrl(themes[0]));
try {
  cli('resize', '1440', '900');
  for (const theme of themes) {
    cli('goto', pageUrl(theme));
    await waitFor(`document.querySelector('#loader.done') && document.documentElement.dataset.theme === '${theme}'`);
    await sleep(wait); // last step settles, callouts placed
    const file = resolve(out, `style-${theme}.jpg`);
    cli('screenshot', `--filename=${file}`);
    const errors = cli('console', 'error').match(/Errors: (\d+)/)?.[1] ?? '?';
    console.log(`${theme.padEnd(18)} ${file}  (console errors: ${errors})`);
  }
} finally {
  cli('close');
}
