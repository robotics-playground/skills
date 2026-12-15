// Build docs are the source of truth: the guide imports them at build time, so it cannot drift from them.
// If the docs live outside the app folder, add `server: { fs: { allow: ['..'] } }` to vite.config.js.
import bomText from '../../docs/bom.csv?raw';
import pinText from '../../docs/pinmap.csv?raw';
import { parseCsv } from '@core/csv.js';

export const bomRows = parseCsv(bomText);
export const pinRows = parseCsv(pinText);

export const partRows = bomRows.filter((row) => row.Ref && row.Ref !== 'TOTAL');
export const totalRow = bomRows.find((row) => row.Ref === 'TOTAL');
