// Joint-space motion with trapezoid velocity profiles. Pure functions (portable to firmware).
// Every joint starts and stops together: the slowest joint sets the duration and the others are
// stretched to it, so their peak speed drops and no joint exceeds its vmax or amax.

/**
 * Fastest trapezoid (or triangle) profile over |distance| with limits vmax (units/s) and amax (units/s²).
 * Returns { distance, sign, v, a, tAcc, tFlat, duration }.
 */
export function trapezoid(distance, vmax, amax) {
  const d = Math.abs(distance);
  const sign = Math.sign(distance) || 1;
  if (d < 1e-12) return { distance: 0, sign, v: 0, a: amax, tAcc: 0, tFlat: 0, duration: 0 };
  let tAcc = vmax / amax;
  if (amax * tAcc * tAcc >= d) {
    // Triangle: never reaches vmax.
    tAcc = Math.sqrt(d / amax);
    return { distance: d, sign, v: amax * tAcc, a: amax, tAcc, tFlat: 0, duration: 2 * tAcc };
  }
  const tFlat = (d - amax * tAcc * tAcc) / vmax;
  return { distance: d, sign, v: vmax, a: amax, tAcc, tFlat, duration: 2 * tAcc + tFlat };
}

/**
 * Trapezoid over |distance| that lasts exactly `duration`, accelerating at `amax`. The cruise speed is the
 * smaller root of v² - a·T·v + a·d = 0. `duration` must be at least the fastest triangle time 2·sqrt(d/a).
 */
export function stretchTrapezoid(distance, amax, duration) {
  const d = Math.abs(distance);
  const sign = Math.sign(distance) || 1;
  if (d < 1e-12 || duration <= 0) return { distance: 0, sign, v: 0, a: amax, tAcc: 0, tFlat: duration, duration: Math.max(0, duration) };
  const discriminant = Math.max(0, amax * amax * duration * duration - 4 * amax * d);
  const v = (amax * duration - Math.sqrt(discriminant)) / 2;
  const tAcc = v / amax;
  return { distance: d, sign, v, a: amax, tAcc, tFlat: Math.max(0, duration - 2 * tAcc), duration };
}

/** Position s (signed), velocity and acceleration of a profile at time t (clamped to 0..duration). */
export function sampleTrapezoid(profile, t) {
  const { sign, v, a, tAcc, tFlat, duration, distance } = profile;
  if (distance === 0) return { s: 0, v: 0, a: 0 };
  const time = Math.min(Math.max(t, 0), duration);
  let s;
  let velocity;
  let acceleration;
  if (time < tAcc) {
    s = 0.5 * a * time * time;
    velocity = a * time;
    acceleration = a;
  } else if (time < tAcc + tFlat) {
    s = 0.5 * a * tAcc * tAcc + v * (time - tAcc);
    velocity = v;
    acceleration = 0;
  } else {
    const left = duration - time;
    s = distance - 0.5 * a * left * left;
    velocity = a * left;
    acceleration = time >= duration ? 0 : -a;
  }
  return { s: sign * s, v: sign * velocity, a: sign * acceleration };
}

/**
 * Synchronised joint move from q0 to q1 (degrees). limits: [{ vmax, amax }] per joint.
 * Returns { from, to, duration, profiles, sample(t) -> { q, qd, done } }.
 */
export function planJointMove(q0, q1, limits) {
  const fastest = q0.map((start, index) => trapezoid(q1[index] - start, limits[index].vmax, limits[index].amax));
  const duration = Math.max(0, ...fastest.map((profile) => profile.duration));
  const profiles = q0.map((start, index) => stretchTrapezoid(q1[index] - start, limits[index].amax, duration));
  return {
    from: [...q0],
    to: [...q1],
    duration,
    profiles,
    sample(t) {
      const states = profiles.map((profile) => sampleTrapezoid(profile, t));
      return {
        q: q0.map((start, index) => start + states[index].s),
        qd: states.map((state) => state.v),
        done: t >= duration,
      };
    },
  };
}

/** Peak Cartesian speed (mm/s) of a joint move, sampled at `samples` points; `fk(q)` -> { x, y, z }. */
export function peakTcpSpeed(move, fk, samples = 60) {
  if (move.duration === 0) return 0;
  let peak = 0;
  let previous = fk(move.sample(0).q);
  const dt = move.duration / samples;
  for (let index = 1; index <= samples; index += 1) {
    const point = fk(move.sample(index * dt).q);
    peak = Math.max(peak, Math.hypot(point.x - previous.x, point.y - previous.y, point.z - previous.z) / dt);
    previous = point;
  }
  return peak;
}

/**
 * Joint move whose TCP never goes faster than `maxSpeed` (mm/s): when the fastest plan is too quick, every
 * joint limit is scaled by k (vmax·k, amax·k²), which stretches time by 1/k and keeps the path the same.
 */
export function planWithTcpCap(q0, q1, limits, fk, maxSpeed) {
  let move = planJointMove(q0, q1, limits);
  const peak = peakTcpSpeed(move, fk);
  if (peak <= maxSpeed) return move;
  const k = (maxSpeed / peak) * 0.98;
  move = planJointMove(q0, q1, limits.map((limit) => ({ vmax: limit.vmax * k, amax: limit.amax * k * k })));
  return move;
}
