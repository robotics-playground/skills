import { icon } from './icons.js';

/**
 * Playback toolbar bound to a Playback: restart · back · play/pause · speed · forward · "STEP n / m" + progress.
 * container gets class `playbar`. Returns { element, render(), destroy() }. Styles in core.css.
 * options.label(index, count): step label text (default "STEP 2 / 5").
 */
export function createPlaybar(container, playback, { label = (index, count) => `STEP ${index + 1} / ${count}` } = {}) {
  container.classList.add('playbar');
  container.innerHTML = `
    <button data-play="restart" title="Restart (Home)" aria-label="Restart">${icon('restart', 16)}</button>
    <button data-play="back" title="Step back (←)" aria-label="Step back">${icon('stepBack', 16)}</button>
    <button data-play="toggle" class="play" title="Play or pause (Space)" aria-label="Play or pause"></button>
    <button data-play="speed" title="Speed" aria-label="Playback speed"></button>
    <button data-play="next" title="Step forward (→)" aria-label="Step forward">${icon('stepForward', 16)}</button>
    <span class="step-label"></span><span class="step-track"><b></b></span>`;
  const toggleButton = container.querySelector('[data-play="toggle"]');
  const speedButton = container.querySelector('[data-play="speed"]');
  const stepLabel = container.querySelector('.step-label');
  const track = container.querySelector('.step-track b');
  let playing = null;

  const render = () => {
    if (playing !== playback.playing) {
      playing = playback.playing;
      toggleButton.innerHTML = icon(playing ? 'pause' : 'play', 16);
    }
    speedButton.textContent = `${playback.speed}×`;
    const empty = playback.count === 0;
    for (const button of container.querySelectorAll('button')) button.disabled = empty;
    stepLabel.textContent = empty ? 'NO STEPS' : label(playback.index, playback.count);
    track.style.width = `${empty ? 0 : ((playback.index + playback.progress) / playback.count) * 100}%`;
  };

  const onClick = (event) => {
    const action = event.target.closest('[data-play]')?.dataset.play;
    if (action === 'restart') playback.restart();
    if (action === 'back') playback.back();
    if (action === 'toggle') playback.toggle();
    if (action === 'speed') playback.cycleSpeed();
    if (action === 'next') playback.next();
  };
  container.addEventListener('click', onClick);
  const unsubscribe = playback.on('change', render);
  render();
  return {
    element: container,
    render,
    destroy() {
      unsubscribe();
      container.removeEventListener('click', onClick);
    },
  };
}
