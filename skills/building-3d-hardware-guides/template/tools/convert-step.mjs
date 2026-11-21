// Convert a STEP model of the machine into a compressed GLB for the guide, and write a part list with
// the bounding box of every mesh, used to place the build parts on the real faces.
// Run: npm run machine-model -- path/to/machine.step
import { readFile, writeFile, mkdir } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import occtImport from 'occt-import-js';
import { Document, NodeIO } from '@gltf-transform/core';
import { ALL_EXTENSIONS, EXTMeshoptCompression } from '@gltf-transform/extensions';
import { meshopt, simplify, weld, dedup, prune, quantize } from '@gltf-transform/functions';
import { MeshoptEncoder, MeshoptSimplifier } from 'meshoptimizer';

if (!process.argv[2]) throw new Error('usage: npm run machine-model -- path/to/machine.step');
const STEP_PATH = process.argv[2];
const OUTPUT_DIR = new URL('../public/models/', import.meta.url);
const GLB_PATH = new URL('machine.glb', OUTPUT_DIR);
const PARTS_PATH = new URL('machine-parts.json', OUTPUT_DIR);
// Keep 25 % of the triangles of curved parts: enough for a toon render at guide zoom levels.
const SIMPLIFY_RATIO = 0.25;
const SIMPLIFY_ERROR = 0.002;

const occt = await occtImport();
const result = occt.ReadStepFile(new Uint8Array(await readFile(STEP_PATH)), {
  linearUnit: 'millimeter',
  linearDeflectionType: 'bounding_box_ratio',
  linearDeflection: 0.002,
  angularDeflection: 0.6,
});
if (!result.success) throw new Error('STEP import failed');

const document = new Document();
const buffer = document.createBuffer();
const scene = document.createScene('Machine');
const materials = new Map();
const parts = [];

function material(color) {
  const key = color ? color.map((value) => value.toFixed(2)).join(',') : 'none';
  if (!materials.has(key)) {
    materials.set(key, document.createMaterial(key).setBaseColorFactor(color ? [...color, 1] : [0.6, 0.6, 0.62, 1]));
  }
  return materials.get(key);
}

function addMesh(index, path) {
  const source = result.meshes[index];
  const position = Float32Array.from(source.attributes.position.array);
  const indices = Uint32Array.from(source.index.array);
  const primitive = document.createPrimitive()
    .setAttribute('POSITION', document.createAccessor().setType('VEC3').setArray(position).setBuffer(buffer))
    .setIndices(document.createAccessor().setType('SCALAR').setArray(indices).setBuffer(buffer))
    .setMaterial(material(source.color));
  if (source.attributes.normal) {
    primitive.setAttribute('NORMAL', document.createAccessor().setType('VEC3').setArray(Float32Array.from(source.attributes.normal.array)).setBuffer(buffer));
  }
  const name = `${path}/${source.name || `mesh${index}`}`;
  const mesh = document.createMesh(name).addPrimitive(primitive);
  scene.addChild(document.createNode(name).setMesh(mesh));

  const min = [Infinity, Infinity, Infinity];
  const max = [-Infinity, -Infinity, -Infinity];
  for (let offset = 0; offset < position.length; offset += 3) {
    for (let axis = 0; axis < 3; axis += 1) {
      min[axis] = Math.min(min[axis], position[offset + axis]);
      max[axis] = Math.max(max[axis], position[offset + axis]);
    }
  }
  parts.push({ name, min: min.map((value) => +value.toFixed(1)), max: max.map((value) => +value.toFixed(1)) });
}

function walk(node, path) {
  const here = path ? `${path}/${node.name}` : node.name;
  for (const index of node.meshes) addMesh(index, here);
  for (const child of node.children) walk(child, here);
}
walk(result.root, '');

await MeshoptEncoder.ready;
await MeshoptSimplifier.ready;
document.createExtension(EXTMeshoptCompression).setRequired(true).setEncoderOptions({ method: EXTMeshoptCompression.EncoderMethod.QUANTIZE });
await document.transform(
  dedup(),
  weld(),
  simplify({ simplifier: MeshoptSimplifier, ratio: SIMPLIFY_RATIO, error: SIMPLIFY_ERROR }),
  prune(),
  quantize(),
  meshopt({ encoder: MeshoptEncoder }),
);

await mkdir(OUTPUT_DIR, { recursive: true });
const io = new NodeIO().registerExtensions(ALL_EXTENSIONS).registerDependencies({ 'meshopt.encoder': MeshoptEncoder });
await io.write(fileURLToPath(GLB_PATH), document);
await writeFile(PARTS_PATH, JSON.stringify(parts, null, 1));
const glbSize = (await readFile(GLB_PATH)).length;
console.log(`${parts.length} meshes, GLB ${(glbSize / 1e6).toFixed(2)} MB`);
