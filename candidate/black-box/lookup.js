// Usage: node candidate/black-box/lookup.js [search term]
// No term prints the whole handover.
import fs from 'node:fs';

const data = JSON.parse(fs.readFileSync(new URL('./handover.json', import.meta.url), 'utf8'));
const term = (process.argv[2] || '').toLowerCase();

for (const [section, value] of Object.entries(data)) {
  const entries = Array.isArray(value) ? value : Object.entries(Object(value));
  const hits = entries.filter((e) => JSON.stringify(e).toLowerCase().includes(term));
  if (typeof value === 'string' || !hits.length) continue;
  console.log(`\n## ${section}`);
  hits.forEach((e) => console.log('-', JSON.stringify(e)));
}