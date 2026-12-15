// Optional sound: a short soft tick on each stop change. Off by default; no audio files (WebAudio oscillator).
// The audio context is created on the first toggle (a user gesture), so the page never plays sound on its own.

export function createSound(button) {
  let context = null;
  const sound = { enabled: false };
  const render = () => {
    button.setAttribute('aria-pressed', String(sound.enabled));
    button.textContent = sound.enabled ? '♪ on' : '♪ off';
    button.title = `Sound ${sound.enabled ? 'on' : 'off'} (M)`;
  };
  sound.toggle = () => {
    sound.enabled = !sound.enabled;
    if (sound.enabled && !context) {
      try { context = new AudioContext(); } catch { sound.enabled = false; }
    }
    render();
    if (sound.enabled) sound.tick(660);
  };
  sound.tick = (frequency = 520) => {
    if (!sound.enabled || !context) return;
    const now = context.currentTime;
    const osc = context.createOscillator();
    const gain = context.createGain();
    osc.frequency.value = frequency;
    gain.gain.setValueAtTime(0.0001, now);
    gain.gain.exponentialRampToValueAtTime(0.06, now + 0.01);
    gain.gain.exponentialRampToValueAtTime(0.0001, now + 0.16);
    osc.connect(gain).connect(context.destination);
    osc.start(now);
    osc.stop(now + 0.18);
  };
  button.addEventListener('click', () => sound.toggle());
  render();
  return sound;
}
