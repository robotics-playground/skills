// Product data: the single source of truth for the tour. Panels, the 3D model, the kinematics and the tests
// all read these numbers. Every value carries its source:
//   datasheet  maker's datasheet       listing  shop listing / catalogue
//   estimate   our calculation or guess decided  our own design choice
// Units: mm, g, degrees, seconds. Replace this file first when you adapt the shell to your product.

const v = (value, unit, source, note = '') => ({ value, unit, source, note });

/** Servo models used by the joints. Body = L x W x H without the output spline. */
export const SERVOS = {
  DS3218MG: {
    model: 'DS3218MG',
    body: [40, 20, 40.5], // (listing)
    tabSpan: 54.5, // mounting tab tip to tip (listing)
    tabHeight: 28.5, // tab underside above the case bottom (listing)
    shaftOffset: 10, // spline axis from the short end (listing)
    mass: v(60, 'g', 'listing'),
    stallTorque: v(21.5, 'kg·cm', 'listing', 'at 6.8 V'),
    speed: v(0.16, 's/60°', 'listing', 'at 5 V'),
    range: v(270, '°', 'listing', '270° version'),
    hornKind: 'disc',
  },
  MG996R: {
    model: 'MG996R',
    body: [40.7, 19.7, 42.9], // (listing)
    tabSpan: 54,
    tabHeight: 30,
    shaftOffset: 10,
    mass: v(55, 'g', 'listing'),
    stallTorque: v(11, 'kg·cm', 'listing', 'at 6 V'),
    speed: v(0.14, 's/60°', 'listing', 'at 6 V'),
    range: v(180, '°', 'listing'),
    hornKind: 'disc',
  },
  MG90S: {
    model: 'MG90S',
    body: [22.8, 12.2, 22.7], // (listing; 28.5 incl. spline)
    tabSpan: 32.2,
    tabHeight: 15.9,
    shaftOffset: 5.9,
    mass: v(13.4, 'g', 'listing'),
    stallTorque: v(2.2, 'kg·cm', 'listing', 'at 6 V'),
    speed: v(0.08, 's/60°', 'listing', 'at 6 V'),
    range: v(180, '°', 'listing'),
    hornKind: 'arm',
  },
};

/** Arm geometry for the kinematics. Planar chain after the base yaw. */
export const GEOMETRY = {
  shoulderHeight: v(110, 'mm', 'decided', 'bench to shoulder axis'),
  upperArm: v(120, 'mm', 'decided', 'shoulder axis to elbow axis'),
  forearm: v(120, 'mm', 'decided', 'elbow axis to wrist axis'),
  tool: v(95, 'mm', 'decided', 'wrist axis to fingertip centre (TCP)'),
  base: { width: v(150, 'mm', 'decided'), depth: v(150, 'mm', 'decided'), height: v(40, 'mm', 'decided', 'incl. 4 mm feet') },
  baseKeepOut: { radius: 85, height: 60 }, // TCP may not enter this cylinder around the base (decided)
  gripperStroke: v(40, 'mm', 'decided', 'finger gap fully open'),
};

/**
 * Joints in chain order. Angles:
 *  yaw       about the vertical axis, 0 = forward (+x), positive turns toward +y (left)
 *  shoulder  upper arm angle from horizontal, 90 = straight up
 *  elbow     forearm angle relative to the upper arm, 0 = straight, negative bends down
 *  wrist     tool angle relative to the forearm
 * vmax / amax: our motion limits (decided), below the servo listing speed.
 */
export const JOINTS = [
  { id: 'yaw', name: 'BASE YAW', servo: 'DS3218MG', min: -135, max: 135, home: 0, vmax: 120, amax: 360, key: 'J1' },
  { id: 'shoulder', name: 'SHOULDER', servo: 'DS3218MG', min: 5, max: 175, home: 100, vmax: 90, amax: 300, key: 'J2' },
  { id: 'elbow', name: 'ELBOW', servo: 'MG996R', min: -150, max: 30, home: -110, vmax: 120, amax: 400, key: 'J3' },
  { id: 'wrist', name: 'WRIST PITCH', servo: 'MG90S', min: -120, max: 60, home: -60, vmax: 180, amax: 600, key: 'J4' },
];

export const GRIPPER = { servo: 'MG90S', stroke: 40, closeSeconds: 0.45, gear: { teeth: 20, module: 0.8 } }; // (decided)

/** Blocks in the parts tray and the place spots on the mat (robot frame: x forward, y left, z up, mm). */
export const WORKCELL = {
  block: { size: 25, mass: 15 }, // painted beech cubes (listing)
  tray: { center: [150, 120], size: [70, 150, 14], floor: 4 }, // (decided)
  blocks: [
    { id: 'B1', color: 0xe2662a, at: [150, 75] },
    { id: 'B2', color: 0x6b7a3c, at: [150, 120] },
    { id: 'B3', color: 0xd9cfb4, at: [150, 165] },
  ],
  places: [[175, -70], [175, -110], [175, -150]],
  hover: 45, // approach height above a grasp point (decided)
  homePitch: -90, // tool points straight down to pick (decided)
};

/** Named parts: hover spec, part tooltip and mass budget. `ref` is the key on the 3D part. */
export const PARTS = {
  base: { name: 'BASE HOUSING', spec: 'PC-ABS shell, 150×150×36', material: 'plastic', mass: v(180, 'g', 'estimate'), source: 'decided' },
  weight: { name: 'BALLAST PLATE', spec: 'Steel S235, 130×130×6', material: 'steel', mass: v(796, 'g', 'estimate'), source: 'estimate' },
  feet: { name: 'RUBBER FEET ×4', spec: 'Ø14×4 NBR, adhesive', material: 'rubber', mass: v(4, 'g', 'listing'), source: 'listing' },
  baseScrews: { name: 'LID SCREWS ×4', spec: 'M3×8 ISO 7045 A2', material: 'steel', mass: v(4, 'g', 'datasheet'), source: 'datasheet' },
  pcb: { name: 'CONTROLLER PCB', spec: 'ESP32-S3 + PCA9685, 90×70', material: 'pcb', mass: v(28, 'g', 'estimate'), source: 'decided' },
  jack: { name: 'DC JACK', spec: '5.5×2.1 mm, 6 V 5 A in', material: 'metal', mass: v(3, 'g', 'listing'), source: 'listing' },
  usb: { name: 'USB-C PORT', spec: 'USB 2.0 FS, flashing + serial', material: 'metal', mass: v(1, 'g', 'listing'), source: 'listing' },
  switch: { name: 'POWER SWITCH', spec: 'Rocker, 6 A', material: 'plastic', mass: v(3, 'g', 'listing'), source: 'listing' },
  ledRing: { name: 'STATUS LED RING', spec: '24 × WS2812B on ring PCB Ø128', material: 'pcb', mass: v(9, 'g', 'estimate'), source: 'decided' },
  bearing: { name: 'TURNTABLE BEARING', spec: 'Ball ring Ø100, 6061 races', material: 'aluminium', mass: v(42, 'g', 'listing'), source: 'listing' },
  turntable: { name: 'TURNTABLE PLATE', spec: '6061-T6 Ø96×4, anodised', material: 'aluminium', mass: v(78, 'g', 'estimate'), source: 'estimate' },
  yawServo: { name: 'J1 BASE YAW SERVO', spec: 'DS3218MG 270°, 21.5 kg·cm', material: 'servo', mass: v(60, 'g', 'listing'), source: 'listing' },
  shoulderBracket: { name: 'SHOULDER U-BRACKET', spec: '2 mm 5052 Al, bent', material: 'aluminium', mass: v(34, 'g', 'estimate'), source: 'estimate' },
  shoulderServo: { name: 'J2 SHOULDER SERVO', spec: 'DS3218MG, 21.5 kg·cm', material: 'servo', mass: v(60, 'g', 'listing'), source: 'listing' },
  upperArm: { name: 'UPPER ARM LINK', spec: '2× 2 mm 5052 Al plates, 120 c/c', material: 'aluminium', mass: v(46, 'g', 'estimate'), source: 'estimate' },
  elbowServo: { name: 'J3 ELBOW SERVO', spec: 'MG996R, 11 kg·cm', material: 'servo', mass: v(55, 'g', 'listing'), source: 'listing' },
  forearm: { name: 'FOREARM LINK', spec: '2 mm 5052 Al channel, 120 c/c', material: 'aluminium', mass: v(38, 'g', 'estimate'), source: 'estimate' },
  wristServo: { name: 'J4 WRIST SERVO', spec: 'MG90S, 2.2 kg·cm', material: 'servo', mass: v(13.4, 'g', 'listing'), source: 'listing' },
  wristBracket: { name: 'WRIST BRACKET', spec: '1.5 mm 5052 Al', material: 'aluminium', mass: v(12, 'g', 'estimate'), source: 'estimate' },
  gripperServo: { name: 'GRIPPER SERVO', spec: 'MG90S, 2.2 kg·cm', material: 'servo', mass: v(13.4, 'g', 'listing'), source: 'listing' },
  gears: { name: 'GRIPPER GEAR PAIR', spec: '2 × 20 T, m 0.8, POM', material: 'plastic', mass: v(4, 'g', 'estimate'), source: 'decided' },
  fingers: { name: 'GRIPPER FINGERS ×2', spec: 'PA12 SLS, 40 mm stroke', material: 'plastic', mass: v(16, 'g', 'estimate'), source: 'decided' },
  pads: { name: 'FINGER PADS ×2', spec: 'Shore 40A silicone', material: 'rubber', mass: v(2, 'g', 'estimate'), source: 'estimate' },
  camera: { name: 'WRIST CAMERA', spec: 'OV2640 2 MP, 66° FOV', material: 'pcb', mass: v(8, 'g', 'listing'), source: 'listing' },
  cables: { name: 'SERVO CABLES', spec: '3 × 26 AWG, brown/red/orange', material: 'cable', mass: v(22, 'g', 'estimate'), source: 'estimate' },
  cableClips: { name: 'CABLE CLIPS', spec: 'PA66 snap clips', material: 'plastic', mass: v(3, 'g', 'estimate'), source: 'estimate' },
  horns: { name: 'SERVO HORNS', spec: '25 T Al disc / POM arm', material: 'aluminium', mass: v(18, 'g', 'listing'), source: 'listing' },
  armScrews: { name: 'ARM FASTENERS', spec: 'M3 / M2 ISO 7045 A2', material: 'steel', mass: v(14, 'g', 'estimate'), source: 'estimate' },
  logo: { name: 'ID PLATE', spec: 'Laser-etched Al, serial', material: 'aluminium', mass: v(2, 'g', 'estimate'), source: 'decided' },
};

/** Product identity and headline specs. Values that can be computed are tested against the computation. */
export const PRODUCT = {
  code: 'ARM-4',
  name: 'DESK MANIPULATOR',
  family: 'BENCH ROBOTICS',
  drawing: 'DWG DM-4021',
  revision: 'REV A',
  sheet: 'SHEET 1 OF 1',
  dof: v(4, '', 'decided', '+ gripper'),
  reach: v(335, 'mm', 'estimate', 'upper arm + forearm + tool'),
  payload: v(150, 'g', 'estimate', 'at 250 mm, 50 % shoulder torque'),
  repeatability: v(1.5, 'mm', 'estimate'),
  maxTcpSpeed: v(250, 'mm/s', 'decided'),
  supply: v(6, 'V', 'decided', '5 A adapter'),
  controller: v('ESP32-S3', '', 'decided', 'PCA9685 servo driver'),
  mass: v(1569, 'g', 'estimate', 'sum of the part masses'),
};

/** Shorthands used by the kinematics. */
export const LENGTHS = {
  h0: GEOMETRY.shoulderHeight.value,
  l1: GEOMETRY.upperArm.value,
  l2: GEOMETRY.forearm.value,
  l3: GEOMETRY.tool.value,
};
