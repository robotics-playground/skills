import * as THREE from 'three';
import { boardModel, topOf } from './boardModel.js';
import { signalDots, wire } from './parts/wires.js';

/** Collects parts, named anchors and per-frame updates for one lesson scene. */
export class SceneBuilder {
  constructor() {
    this.root = new THREE.Group();
    this.anchorTable = {};
    this.updates = [];
    this.boards = [];
  }

  add(object, position = [0, 0, 0], rotationY = 0) {
    object.position.set(...position);
    object.rotation.y = rotationY;
    this.root.add(object);
    this.root.updateMatrixWorld(true);
    return object;
  }

  /** Callout leaders end on anchors: `resolve()` returns a world point, read every frame. */
  anchor(name, resolve) {
    this.anchorTable[name] = resolve;
  }

  anchorTop(name, object) {
    this.anchor(name, () => topOf(object));
  }

  addBoard(options, position = [0, 0, 0]) {
    const board = boardModel(options);
    this.boards.push(board);
    this.add(board.group, position);
    Object.assign(this.anchorTable, board.anchors);
    for (const [ref, object] of board.parts) {
      if (!this.anchorTable[ref]) this.anchorTop(ref, object);
    }
    return board;
  }

  /** Per-frame update driven by the simulation: `update(seconds, state)`. */
  onUpdate(update) {
    this.updates.push(update);
  }

  dots(curve, color, speed, count = 4) {
    const runner = signalDots(curve, color, count);
    this.root.add(runner.group);
    this.updates.push((seconds, state) => runner.update(seconds, speed(state)));
  }

  /** Dots along a board route; the route is in board-local coordinates, so the dots join the board group. */
  boardDots(board, routeName, color, speed, count = 4) {
    const runner = signalDots(board.routes[routeName], color, count);
    board.group.add(runner.group);
    this.updates.push((seconds, state) => runner.update(seconds, speed(state)));
  }

  wire(points, color, radius, cornerRadius) {
    const tube = wire(points, color, radius, cornerRadius);
    this.root.add(tube);
    return tube;
  }

  build(simulation, view) {
    this.root.updateMatrixWorld(true);
    return {
      root: this.root,
      view,
      anchor: (name) => {
        const resolve = this.anchorTable[name];
        if (!resolve) throw new Error(`Scene has no anchor "${name}"`);
        return resolve();
      },
      animate: (seconds) => {
        for (const update of this.updates) update(seconds, simulation.state);
      },
      hasBoard: this.boards.length > 0,
      setXray: (on) => this.boards.forEach((board) => board.setXray(on)),
    };
  }
}
