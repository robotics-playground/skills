import { SceneBuilder } from '@core/sceneBuilder.js';
import { signalDots } from '@core/wires.js';
import { boardModel } from './boardModel.js';

/**
 * Scene builder of this shell: core SceneBuilder plus boards. A board registers its parts as groups by BOM ref
 * (part + its solder joints), plus `wires`, `mounts`, `labels` and `board`, its explode vectors and its anchors.
 */
export class LessonSceneBuilder extends SceneBuilder {
  constructor() {
    super();
    this.boards = [];
  }

  addBoard(options, position = [0, 0, 0]) {
    const board = boardModel(options);
    this.boards.push(board);
    this.add(board.group, position);
    Object.assign(this.anchorTable, board.anchors);
    for (const [ref, object] of board.parts) {
      if (!this.anchorTable[ref]) this.anchorTop(ref, object);
      if (/^H\d$/.test(ref)) this.group('mounts', object);
      this.group(ref, object, board.joints.get(ref));
    }
    this.group('wires', board.wires);
    this.group('labels', board.labels);
    this.group('board', board.group);
    for (const [object, vector] of board.explode) this.explode(object, vector);
    return board;
  }

  /** Dots along a board route; the route is in board-local coordinates, so the dots join the board's wire group. */
  boardDots(board, routeName, color, speed, count = 4) {
    const runner = signalDots(board.routes[routeName], color, count);
    board.wires.add(runner.group);
    this.updates.push((seconds, state) => runner.update(seconds, speed(state)));
  }

  build(simulation, view) {
    return super.build(simulation, view, {
      hasBoard: this.boards.length > 0,
      setXray: (on) => this.boards.forEach((board) => board.setXray(on)),
    });
  }
}
