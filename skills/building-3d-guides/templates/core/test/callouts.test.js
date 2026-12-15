import { describe, expect, it } from 'vitest';
import { placeClear } from '../src/callouts.js';

describe('placeClear (callouts avoid a minimap)', () => {
  const minimap = { left: 650, top: 470, right: 890, bottom: 650 };

  it('keeps a card that covers nothing where it is', () => {
    expect(placeClear({ left: 20, top: 20, width: 200, height: 50 }, [minimap])).toEqual({ left: 20, top: 20 });
  });

  it('moves a covering card just above the obstacle', () => {
    expect(placeClear({ left: 630, top: 480, width: 200, height: 50 }, [minimap])).toEqual({ left: 630, top: 470 - 50 - 6 });
  });

  it('moves it to the left when there is no room above', () => {
    expect(placeClear({ left: 630, top: 10, width: 200, height: 50 }, [{ left: 600, top: 20, right: 800, bottom: 300 }])).toEqual({ left: 394, top: 10 });
  });
});
