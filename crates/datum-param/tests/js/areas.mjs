// `areasOf` of a build script, run against a FAKE sketch (docs/targets/FUSION.md §4.3). Started
// by tests/fusion_areas.rs (`--ignored`) with the script's path. No Fusion, no network.
//
// The fake sketch is a random forest of closed loops, each some curves; a loop's children lie
// directly in it. Fusion makes one profile of the inside of every loop, its children cut out,
// and lists profiles, loops and curves in an order of its own: here in a random one.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { stripTypeScriptTypes } from 'node:module';
import vm from 'node:vm';

let seed = 1;
const random = (n) => { seed = (seed * 48271) % 2147483647; return seed % n; };
const shuffled = (rows) => {
  const a = rows.slice();
  for (let i = a.length - 1; i > 0; i--) { const j = random(i + 1); [a[i], a[j]] = [a[j], a[i]]; }
  return a;
};
const collection = (rows) => ({ count: rows.length, item: (i) => rows[i] });
class ObjectCollection {
  static create() { return new ObjectCollection(); }
  rows = [];
  add(x) { this.rows.push(x); }
}

const adsk = { core: { ObjectCollection } };
const code = stripTypeScriptTypes(readFileSync(process.argv[2], 'utf8')).replace(/\nrun\(\);\s*$/, '\n');
const areasOf = vm.runInNewContext(`${code}\nareasOf;`, { adsk });

// A forest of `n` loops: the sketch and, per loop, its depth and number of children.
function forest(n) {
  const loops = [];
  for (let i = 0; i < n; i++) {
    const up = random(3) === 0 ? null : loops[random(Math.max(loops.length, 1))] ?? null;
    const loop = { deep: up ? up.deep + 1 : 0, children: [], curves: Array.from({ length: 1 + random(4) }, (_, k) => ({ entityToken: `${i}/${k}` })) };
    if (up) up.children.push(loop);
    loops.push(loop);
  }
  const boundary = (l, isOuter) => ({ isOuter, profileCurves: collection(shuffled(l.curves).map((sketchEntity) => ({ sketchEntity }))) });
  const profiles = loops.map((l) => ({ l, profileLoops: collection(shuffled([boundary(l, true), ...l.children.map((c) => boundary(c, false))])) }));
  return { loops, sk: { name: 'fake', profiles: collection(shuffled(profiles)) } };
}

let nested = 0;
for (let i = 0; i < 2000; i++) {
  const { loops, sk } = forest(1 + random(24));
  const filled = loops.filter((l) => l.deep % 2 === 0);
  const want = shuffled(filled.map((l) => 1 + l.children.length));
  const got = areasOf({ sk }, want).rows.map((p) => p.l);
  assert.deepEqual(new Set(got), new Set(filled));
  assert.equal(got.length, filled.length);
  if (filled.some((l) => l.deep >= 4)) nested++;
  // one loop more or less in an area is another sketch
  assert.throws(() => areasOf({ sk }, [want[0] + 1, ...want.slice(1)]), /^Error: sketch fake: areas of /);
  assert.throws(() => areasOf({ sk }, [...want, 1]), /^Error: sketch fake: areas of /);
}
assert.ok(nested > 100, 'deep forests: ' + nested);
console.log('2000 sketches, ' + nested + ' with an area four loops deep');
