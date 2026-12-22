// The rollback law on Wasm32: node bench/rollback_wasm.mjs DIR, where DIR is the output of
// `hirsel sdk ts bench --target wasm32-unknown-unknown --entry local/physics_bench@0/rollback/replay -o DIR`.
import { readFile } from 'node:fs/promises';
import { resolve } from 'node:path';
import { pathToFileURL } from 'node:url';

const dir = resolve(process.argv[2]);
const { load } = await import(pathToFileURL(`${dir}/index.js`));
const binding = await load(await readFile(`${dir}/compute.wasm`));
const { replay } = binding.call.modules.rollback.entries;
const budget = { bytes: 1n << 40n, steps: 1n << 62n };

const cases = [
  [7, false, false],
  [61, false, true],
  [110, false, false],
  [110, true, true],
  [160, true, false],
  [20, false, true],
  [70, false, false],
  [84, true, true],
];
let failed = false;
for (const [at, changed, fresh] of cases) {
  for (const shards of [0, 3]) {
    const out = replay(at, changed, fresh, shards, budget);
    const text = JSON.stringify(out, (_, v) => (typeof v === 'bigint' ? v.toString() : v));
    console.log(`restored at ${at} changed ${changed} fresh ${fresh} shards ${shards}: ${text}`);
    failed ||= out.tag !== 'Returned' || out.value[0] !== 0;
  }
}
process.exit(failed ? 1 : 0);
