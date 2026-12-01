// Builds Zenith_polni_manual.pdf from parts/*.html with the pre-installed
// Chromium (Playwright). Two passes: the first finds on which page every
// section marker (@@Sxx@@) landed (pdftotext), the second writes those page
// numbers into the table of contents.
//
//   node docs/polni_manual/build.mjs
import { createRequire } from 'module';
import { readFileSync, readdirSync, writeFileSync } from 'fs';
import { execFileSync } from 'child_process';
import { dirname, join } from 'path';
import { fileURLToPath } from 'url';

const here = dirname(fileURLToPath(import.meta.url));
// CommonJS resolution, so a global / NODE_PATH install of Playwright is found too
const { chromium } = createRequire(import.meta.url)('playwright');
const parts = readdirSync(join(here, 'parts')).filter(f => f.endsWith('.html')).sort();
const src = parts.map(f => readFileSync(join(here, 'parts', f), 'utf8')).join('\n');
const out = join(here, 'Zenith_polni_manual.pdf');

async function render(html) {
  const htmlPath = join(here, 'manual.html');
  writeFileSync(htmlPath, html);
  const browser = await chromium.launch();
  const page = await browser.newPage();
  await page.goto('file://' + htmlPath, { waitUntil: 'load' });
  await page.evaluate(() => document.fonts.ready);
  await page.pdf({ path: out, format: 'A4', printBackground: true, preferCSSPageSize: true });
  await browser.close();
}

await render(src);
const n = parseInt(execFileSync('pdfinfo', [out]).toString().match(/Pages:\s+(\d+)/)[1], 10);
const where = {};
for (let p = 1; p <= n; p++) {
  const t = execFileSync('pdftotext', ['-f', String(p), '-l', String(p), out, '-']).toString();
  for (const m of t.matchAll(/@@(S\d+[a-z]?)@@/g)) if (!(m[1] in where)) where[m[1]] = p;
}
const html2 = src.replace(/<span class="pg" data-s="(S\d+[a-z]?)">[^<]*<\/span>/g,
  (_, id) => `<span class="pg" data-s="${id}">${where[id] ?? '–'}</span>`);
await render(html2);
console.log(`${out}: ${n} pages; sections`, where);
