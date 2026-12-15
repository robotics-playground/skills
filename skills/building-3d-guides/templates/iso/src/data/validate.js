// Checks of lesson data. Returns readable problems; an empty list means the lesson is valid.
import { codeLines } from './helpers.js';
import { sceneIds } from '../iso/scene.js';
import { TONES } from '../iso/scene.js';

export const KINDS = ['CONCEPT', 'STEP', 'PROBLEM'];

function sceneProblems(scene, where) {
  const problems = [];
  const ids = sceneIds(scene);
  const all = [...ids.nodes, ...ids.edges, ...ids.tokens, ...ids.queues, ...ids.chips];
  const seen = new Set();
  for (const id of all) {
    if (seen.has(id)) problems.push(`${where}: duplicate id "${id}"`);
    seen.add(id);
  }
  for (const edge of scene.edges ?? []) {
    for (const end of [edge.from, edge.to]) if (!ids.nodes.has(end)) problems.push(`${where}: edge "${edge.id}" refers to missing node "${end}"`);
  }
  for (const token of scene.tokens ?? []) {
    if (token.on && !ids.edges.has(token.on)) problems.push(`${where}: token "${token.id}" on missing edge "${token.on}"`);
    if (token.onNode && !ids.nodes.has(token.onNode)) problems.push(`${where}: token "${token.id}" on missing node "${token.onNode}"`);
    if (!token.on && !token.onNode && !token.at) problems.push(`${where}: token "${token.id}" has no place`);
    if (token.t !== undefined && (token.t < 0 || token.t > 1)) problems.push(`${where}: token "${token.id}" t outside 0..1`);
  }
  for (const queue of scene.queues ?? []) {
    if (queue.items.length > queue.slots) problems.push(`${where}: queue "${queue.id}" has more items than slots`);
  }
  for (const chip of scene.chips ?? []) {
    if (chip.anchor && !ids.nodes.has(chip.anchor)) problems.push(`${where}: chip "${chip.id}" anchored to missing node "${chip.anchor}"`);
  }
  const highlightable = new Set([...ids.nodes, ...ids.edges, ...ids.tokens]);
  for (const id of scene.highlight ?? []) if (!highlightable.has(id)) problems.push(`${where}: highlight of missing id "${id}"`);
  for (const item of [...(scene.nodes ?? []), ...(scene.edges ?? []), ...(scene.tokens ?? [])]) {
    if (item.tone && !TONES.includes(item.tone)) problems.push(`${where}: "${item.id}" has unknown tone "${item.tone}"`);
  }
  return problems;
}

/** Problems of one lesson: steps, kinds, text, scene references, code line ranges, state rows. */
export function validateLesson(lesson) {
  const problems = [];
  const at = (text) => `${lesson.id}: ${text}`;
  if (!lesson.id || !lesson.title) problems.push(at('lesson needs id and title'));
  const lineCount = codeLines(lesson.code?.text ?? '').length;
  if (!lesson.code?.file || lineCount < 2) problems.push(at('lesson needs a code snippet with a file name'));
  if (lesson.steps.length < 4 || lesson.steps.length > 7) problems.push(at(`has ${lesson.steps.length} steps (want 4–7)`));
  const stepIds = new Set();
  for (const [index, step] of lesson.steps.entries()) {
    const where = at(`step ${index + 1} (${step.id})`);
    if (stepIds.has(step.id)) problems.push(`${where}: duplicate step id`);
    stepIds.add(step.id);
    if (!step.title) problems.push(`${where}: no title`);
    if (!KINDS.includes(step.kind)) problems.push(`${where}: kind "${step.kind}" is not one of ${KINDS.join(', ')}`);
    if (!Array.isArray(step.text) || !step.text.length || step.text.some((p) => !p.trim())) problems.push(`${where}: needs text paragraphs`);
    if (!step.lines?.length) problems.push(`${where}: no code lines to highlight`);
    for (const range of step.lines ?? []) {
      const [first, last] = range;
      if (!(Number.isInteger(first) && Number.isInteger(last) && first >= 1 && last >= first && last <= lineCount)) {
        problems.push(`${where}: code range ${JSON.stringify(range)} outside 1..${lineCount}`);
      }
    }
    if (!step.state?.title || !step.state.rows?.length) problems.push(`${where}: needs a live state card`);
    if (!step.scene) problems.push(`${where}: no scene`);
    else problems.push(...sceneProblems(step.scene, where));
  }
  return problems;
}
