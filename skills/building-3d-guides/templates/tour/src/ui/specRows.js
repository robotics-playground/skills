// Rows of the SPEC table, built from data/product.js only (tested: the table never drifts from the data).
import { JOINTS, PRODUCT, SERVOS, GRIPPER } from '../data/product.js';

const unit = (entry) => (entry.unit ? ` ${entry.unit.toUpperCase()}` : '');
export const formatValue = (entry) => `${entry.value}${unit(entry)}`;

/** [{ key, label, value, source }] for the SPEC panel. */
export function specRows(product = PRODUCT, joints = JOINTS, servos = SERVOS, gripper = GRIPPER) {
  const rows = [
    { key: 'reach', label: 'REACH', value: formatValue(product.reach), source: product.reach.source },
    { key: 'payload', label: 'PAYLOAD', value: formatValue(product.payload), source: product.payload.source },
    { key: 'dof', label: 'DOF', value: `${product.dof.value} + GRIP`, source: product.dof.source },
    { key: 'mass', label: 'MASS', value: `${(product.mass.value / 1000).toFixed(2)} KG`, source: product.mass.source },
    { key: 'repeatability', label: 'REPEAT', value: `±${formatValue(product.repeatability)}`, source: product.repeatability.source },
    { key: 'maxTcpSpeed', label: 'TCP SPEED', value: formatValue(product.maxTcpSpeed), source: product.maxTcpSpeed.source },
    { key: 'supply', label: 'SUPPLY', value: formatValue(product.supply), source: product.supply.source },
    { key: 'controller', label: 'MCU', value: product.controller.value, source: product.controller.source },
  ];
  for (const joint of joints) rows.push({ key: `servo-${joint.id}`, label: `${joint.key} SERVO`, value: servos[joint.servo].model, source: 'listing' });
  rows.push({ key: 'servo-gripper', label: 'GRIP SERVO', value: servos[gripper.servo].model, source: 'listing' });
  return rows;
}
