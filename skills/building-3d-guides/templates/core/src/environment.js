import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

/** Tone mapping names accepted by Stage and applyToneMapping. */
export const TONE_MAPPINGS = {
  none: THREE.NoToneMapping,
  neutral: THREE.NeutralToneMapping,
  aces: THREE.ACESFilmicToneMapping,
  agx: THREE.AgXToneMapping,
};

/** Set renderer tone mapping by name ('none' | 'neutral' | 'aces' | 'agx') and exposure. */
export function applyToneMapping(renderer, name = 'neutral', exposure = 1) {
  if (!(name in TONE_MAPPINGS)) throw new Error(`Unknown tone mapping "${name}"`);
  renderer.toneMapping = TONE_MAPPINGS[name];
  renderer.toneMappingExposure = exposure;
}

/**
 * Soft studio reflections without HDR files: RoomEnvironment baked through PMREM into scene.environment.
 * Returns the environment texture; call `.dispose()` on it when the scene goes away.
 */
export function applyRoomEnvironment(renderer, scene, { intensity = 0.75, blur = 0.04 } = {}) {
  const generator = new THREE.PMREMGenerator(renderer);
  const room = new RoomEnvironment();
  const texture = generator.fromScene(room, blur).texture;
  room.dispose();
  generator.dispose();
  scene.environment = texture;
  scene.environmentIntensity = intensity;
  return texture;
}
