import { partRows, pinRows, totalRow } from '../data/catalog.js';
import { GUIDE } from '../data/guide.js';

const escape = (value) => String(value).replace(/[&<>"]/g, (character) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[character]);
const money = (value) => Number(value).toLocaleString(GUIDE.currency.locale, { style: 'currency', currency: GUIDE.currency.code });
export const hex = (color) => `#${color.toString(16).padStart(6, '0')}`;
export { escape, money };

/** BOM / scene refs a pin-map row touches, e.g. "J3-3" -> J3, "J1-2" -> J1. Pure. */
export function pinRowRefs(row) {
  return ['Socket pin', 'Plug pin'].map((column) => row[column]).filter((value) => value && value !== '-').map((value) => value.split('-')[0]);
}

/** Pin map rows for the given signals (all rows when signals is empty), every CSV column shown. */
export function pinTable(signals) {
  const rows = signals?.length ? pinRows.filter((row) => signals.includes(row.Signal)) : pinRows;
  const columns = Object.keys(pinRows[0] ?? {});
  const head = columns.map((column) => `<th>${escape(column.toUpperCase())}</th>`).join('');
  const body = rows.map((row) => `<tr data-keys="${pinRowRefs(row).join(',')}">${columns.map((column) => `<td class="mono">${escape(row[column])}</td>`).join('')}</tr>`).join('');
  return `<table class="data"><thead><tr>${head}</tr></thead><tbody>${body}</tbody></table><p class="source">From docs/pinmap.csv</p>`;
}

/** BOM rows whose Ref list contains one of the given refs (all rows when refs is null). */
export function partTable(refs, { withTotal = false } = {}) {
  const rows = refs ? partRows.filter((row) => row.Ref.split(',').some((ref) => refs.includes(ref.trim()))) : partRows;
  const body = rows.map((row) => {
    const link = row.Link?.startsWith('http') ? `<a href="${escape(row.Link)}" target="_blank" rel="noopener">listing</a>` : '';
    return `<tr data-keys="${escape(row.Ref.replace(/\s/g, ''))}"><td class="mono">${escape(row.Ref)}</td><td>${escape(row.Qty)}</td>
      <td>${escape(row.Part)}<br><span class="source">${escape(row.Notes)}</span></td>
      <td class="mono">${money(row['Line total'])}</td><td>${link}</td></tr>`;
  }).join('');
  const total = withTotal ? `<tr class="total"><td>TOTAL</td><td></td><td>${escape(totalRow.Notes)}</td><td class="mono">${money(totalRow['Line total'])}</td><td></td></tr>` : '';
  return `<table class="data"><thead><tr><th>REF</th><th>QTY</th><th>PART</th><th>COST</th><th></th></tr></thead><tbody>${body}${total}</tbody></table>
    <p class="source">From docs/bom.csv${withTotal ? '' : ` · BOM total ${money(totalRow['Line total'])}`}</p>`;
}

export function specTable(specs) {
  const body = specs.map(([name, value, source]) => `<tr><td>${escape(name)}</td><td>${escape(value)}</td><td class="source">${escape(source)}</td></tr>`).join('');
  return `<table class="data"><thead><tr><th>ITEM</th><th>VALUE</th><th>SOURCE</th></tr></thead><tbody>${body}</tbody></table>`;
}
