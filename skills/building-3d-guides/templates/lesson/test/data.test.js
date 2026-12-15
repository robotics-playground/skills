import { describe, expect, it } from 'vitest';
import { parseCsv } from '../src/data/csv.js';
import { partRows, pinRows, totalRow } from '../src/data/catalog.js';

describe('parseCsv', () => {
  it('reads quoted fields with commas and escaped quotes', () => {
    const rows = parseCsv('\uFEFFa,b,c\r\n1,"x, y","say ""hi"""\r\n');
    expect(rows).toEqual([{ a: '1', b: 'x, y', c: 'say "hi"' }]);
  });

  it('keeps empty fields', () => {
    expect(parseCsv('a,b\n,2\n')).toEqual([{ a: '', b: '2' }]);
  });
});

describe('catalog (docs/bom.csv, docs/pinmap.csv)', () => {
  it('BOM line totals add up to the TOTAL row', () => {
    const cents = (text) => Math.round(Number(text || 0) * 100);
    const sum = partRows.reduce((total, row) => total + cents(row['Line total']), 0);
    expect(sum).toBe(cents(totalRow['Line total']));
  });

  it('each BOM line total is quantity x unit cost', () => {
    for (const row of partRows) expect(Number(row['Line total']), row.Ref).toBeCloseTo(Number(row.Qty) * Number(row['Unit cost']), 2);
  });

  it('pin map has one PWM pin per channel', () => {
    expect(pinRows.filter((row) => row.Signal === 'PWM').map((row) => row.Channel)).toEqual(['1', '2']);
  });
});
