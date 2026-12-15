import * as THREE from 'three';
import { describe, expect, it } from 'vitest';
import { edgesSkipped, nextMode, RENDER_MODES, RenderModes, renderRole } from '../src/renderModes.js';

function scene() {
  const root = new THREE.Group();
  const shellMaterial = new THREE.MeshStandardMaterial({ color: 0x333333 });
  const shell = new THREE.Mesh(new THREE.BoxGeometry(10, 10, 10), shellMaterial);
  const inner = new THREE.Group();
  inner.userData.renderRole = 'inner';
  const servo = new THREE.Mesh(new THREE.BoxGeometry(4, 4, 4), new THREE.MeshStandardMaterial({ color: 0x111111 }));
  inner.add(servo);
  const decal = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), new THREE.MeshBasicMaterial({ color: 0xffffff }));
  const cables = new THREE.Group();
  cables.userData.noEdges = true;
  cables.userData.renderRole = 'inner';
  const cable = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 5), new THREE.MeshStandardMaterial());
  cables.add(cable);
  const glass = new THREE.Mesh(new THREE.SphereGeometry(1), new THREE.MeshStandardMaterial({ transparent: true, opacity: 0.2 }));
  root.add(shell, inner, decal, cables, glass);
  return { root, shell, shellMaterial, servo, decal, cable, glass };
}

describe('renderModes', () => {
  it('role comes from the nearest renderRole, unlit materials are kept', () => {
    const { shell, servo, decal } = scene();
    expect(renderRole(shell)).toBe('shell');
    expect(renderRole(servo)).toBe('inner');
    expect(renderRole(decal)).toBe('keep');
  });

  it('nextMode cycles through the modes', () => {
    expect(RENDER_MODES.map(nextMode)).toEqual(['line', 'xray', 'shaded']);
  });

  it('adds ink edges once, except to kept meshes and noEdges groups', () => {
    const { root, shell, decal, cable } = scene();
    const modes = new RenderModes(root);
    modes.refresh();
    const edgeCount = (mesh) => mesh.children.filter((child) => child.userData.edges).length;
    expect(edgeCount(shell)).toBe(1);
    expect(edgeCount(decal)).toBe(0);
    expect(edgesSkipped(cable)).toBe(true);
    expect(edgeCount(cable)).toBe(0);
  });

  it('line and x-ray swap materials; shaded restores the originals exactly', () => {
    const { root, shell, shellMaterial, servo, decal, glass } = scene();
    const modes = new RenderModes(root);
    const servoMaterial = servo.material;
    modes.set('line');
    expect(shell.material).toBe(modes.materials.lineSurface);
    expect(servo.material).toBe(modes.materials.lineSurface);
    expect(glass.material).toBe(modes.materials.lineGlass);
    expect(decal.material.isMeshBasicMaterial).toBe(true);
    modes.set('xray');
    expect(shell.material).toBe(modes.materials.xrayShell);
    expect(servo.material).toBe(modes.materials.xrayInner);
    expect(shell.castShadow).toBe(false);
    modes.set('shaded');
    expect(shell.material).toBe(shellMaterial);
    expect(servo.material).toBe(servoMaterial);
  });

  it('any mode order works: x-ray then line still swaps every shell (role read from the own material)', () => {
    const { root, shell, servo } = scene();
    const modes = new RenderModes(root);
    for (const [mode, expected] of [['xray', 'xrayShell'], ['line', 'lineSurface'], ['xray', 'xrayShell'], ['shaded', null], ['line', 'lineSurface']]) {
      modes.set(mode);
      if (expected) expect(shell.material).toBe(modes.materials[expected]);
      expect(renderRole(shell)).toBe('shell');
    }
    expect(servo.material).toBe(modes.materials.lineSurface);
  });

  it('rejects unknown modes and tells listeners about changes', () => {
    const { root } = scene();
    const modes = new RenderModes(root);
    const seen = [];
    modes.onChange((mode) => seen.push(mode));
    modes.set('xray');
    expect(seen).toEqual(['xray']);
    expect(() => modes.set('neon')).toThrow();
  });

  it('setColors recolours the mode materials in place (theme switch keeps the same materials)', () => {
    const { root, shell, servo } = scene();
    const modes = new RenderModes(root);
    modes.set('line');
    const lineMaterial = shell.material;
    modes.setColors({ paper: 0x10151c, ink: 0xd6e2ee, accent: 0x4fd8e8, shadedInk: 0x9fb4cc });
    expect(shell.material).toBe(lineMaterial);
    expect(lineMaterial.userData.hatch.hatchPaper.value.getHex()).toBe(0x10151c);
    expect(lineMaterial.userData.hatch.hatchInk.value.getHex()).toBe(0xd6e2ee);
    expect(shell.userData.modeEdges.material.color.getHex()).toBe(0xd6e2ee);
    modes.set('xray');
    expect(servo.material.color.getHex()).toBe(0x4fd8e8);
    modes.set('shaded');
    expect(shell.userData.modeEdges.material.color.getHex()).toBe(0x9fb4cc);
  });
});
