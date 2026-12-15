import { safeStorage } from './progress.js';
import { queryParam } from './urlState.js';

/**
 * Adaptive pixel ratio. Feed it frame times; it lowers the ratio when frames stay slow and raises it again
 * after a long run of fast frames. Pure (no DOM): `sample(ms)` returns the new ratio, or null when unchanged.
 */
export class AdaptiveQuality {
  constructor({ max = 2, min = 0.5, slowMs = 45, fastMs = 20, slowFrames = 12, fastFrames = 240, factor = 0.75 } = {}) {
    Object.assign(this, { max, min, slowMs, fastMs, slowFrames, fastFrames, factor });
    this.ratio = max;
    this.slow = 0;
    this.fast = 0;
  }

  sample(frameMs) {
    // A hidden tab or a breakpoint gives one huge frame: not a sign of a slow GPU.
    if (!(frameMs > 0) || frameMs > 500) return null;
    if (frameMs > this.slowMs) {
      this.slow += 1;
      this.fast = 0;
    } else if (frameMs < this.fastMs) {
      this.fast += 1;
      this.slow = 0;
    }
    if (this.slow >= this.slowFrames && this.ratio > this.min) {
      this.slow = 0;
      this.ratio = Math.max(this.min, +(this.ratio * this.factor).toFixed(3));
      return this.ratio;
    }
    if (this.fast >= this.fastFrames && this.ratio < this.max) {
      this.fast = 0;
      this.ratio = Math.min(this.max, +(this.ratio / this.factor).toFixed(3));
      return this.ratio;
    }
    return null;
  }
}

const LOW_KEY = '3d-guides:low-quality';

/** True when low quality is asked for: `?low=1` in the URL, or saved with setLowQualityPreference(true). */
export function lowQualityRequested(search = globalThis.location?.search ?? '', storage = safeStorage()) {
  const param = queryParam('low', search);
  if (param !== null) return param !== '0';
  try {
    return storage?.getItem(LOW_KEY) === '1';
  } catch {
    return false;
  }
}

/** Remember the low-quality choice in this browser. */
export function setLowQualityPreference(on, storage = safeStorage()) {
  try {
    storage?.setItem(LOW_KEY, on ? '1' : '0');
  } catch {
    // Not saved; the choice lasts for this page view.
  }
}

/**
 * Connect quality control to a Stage: adaptive pixel ratio every frame, and low quality (no shadows,
 * pixel ratio 1) when requested. Returns { quality, setLow(on), low }.
 */
export function attachQuality(stage, { low = lowQualityRequested(), ...options } = {}) {
  const max = Math.min(globalThis.devicePixelRatio || 1, 2);
  const quality = new AdaptiveQuality({ max, ...options });
  const control = {
    quality,
    low,
    setLow(on) {
      control.low = on;
      stage.setLowQuality(on);
      stage.setPixelRatio(on ? 1 : quality.ratio);
    },
  };
  control.setLow(low);
  stage.onFrame((_seconds, rawSeconds) => {
    if (control.low) return;
    const ratio = quality.sample(rawSeconds * 1000);
    if (ratio !== null) stage.setPixelRatio(ratio);
  });
  return control;
}
