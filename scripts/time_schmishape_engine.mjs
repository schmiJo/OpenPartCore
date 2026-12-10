// Times SchmiShape's engine as WebAssembly in Node, doing what the app does again and again with a large STEP import: adding
// it, its display mesh, rebuilding with nothing changed, listing planes and holes, showing the document with and without its
// big texts, opening it again, and deleting the import and putting it back under its id. Memory is the instance's, which
// only grows, so it's the most it has used so far.
//
// Build the engine against this repository first, e.g. as scripts/schmishape_check.sh does, then:
// node scripts/time_schmishape_engine.mjs <schmishape_engine.wasm> <file.step>
import { readFileSync } from 'node:fs';
const [wasmPath, stepPath] = process.argv.slice(2);
const dec = new TextDecoder(), enc = new TextEncoder();
let memory;
const imports = { env: {
  sx_on_panic: (p, n) => console.log('  panic:', dec.decode(new Uint8Array(memory.buffer, p, n)).slice(0, 300)),
  sx_progress: () => {},
} };
const { instance } = await WebAssembly.instantiate(readFileSync(wasmPath), imports);
const x = instance.exports;
memory = x.memory;
x.sx_init();
const mb = () => (memory.buffer.byteLength / 1048576).toFixed(0);
function call(name, args) {
  const text = enc.encode(JSON.stringify({ name, arguments: args }));
  const p = x.sx_alloc(text.length) >>> 0;
  new Uint8Array(memory.buffer, p, text.length).set(text);
  const out = x.sx_call(p, text.length) >>> 0;
  return JSON.parse(dec.decode(new Uint8Array(memory.buffer, out, x.sx_out_len() >>> 0)));
}
function states(r) {
  try {
    const s = JSON.parse(r.content.at(-1).text);
    const count = (w) => s.features.filter((f) => f.state === w).length;
    return `${count('rebuilt')} rebuilt, ${count('reused')} reused`;
  } catch { return ''; }
}
function time(what, name, args) {
  const t = performance.now();
  let r;
  try { r = call(name, args); } catch (e) {
    console.log(`${what}: trapped after ${((performance.now() - t) / 1000).toFixed(2)} s: ${e.message}, memory ${mb()} MB`);
    process.exit(0);
  }
  const words = r.content?.[0]?.text ?? '';
  console.log(`${what}: ${((performance.now() - t) / 1000).toFixed(2)} s, ${words.length} bytes back, memory ${mb()} MB${r.isError ? ', refused: ' + words.slice(0, 200) : ''} ${states(r)}`);
  return r;
}
function mesh(what) {
  const t = performance.now();
  try { x.sx_mesh(-1, 0); } catch (e) { console.log(`${what}: trapped: ${e.message}`); process.exit(0); }
  console.log(`${what}: ${((performance.now() - t) / 1000).toFixed(2)} s, memory ${mb()} MB`);
}
const step = readFileSync(stepPath, 'utf8');
const feature = { type: 'import_step', text: step, mode: 'new_body' };
time('feature_add, the import', 'feature_add', { feature });
mesh('display mesh');
time('rebuild, nothing changed', 'rebuild', {});
time('rebuild, nothing changed', 'rebuild', {});
time('planes_list', 'planes_list', {});
time('holes_list', 'holes_list', {});
time('document_show, big texts left out', 'document_show', { omit_texts_over: 100000 });
const whole = time('document_show, whole', 'document_show', {}).content[0].text;
time('document_open, the same document', 'document_open', { text: whole });
mesh('display mesh after');
time('feature_delete, the import', 'feature_delete', { id: 1 });
time('feature_add, the import under id 1', 'feature_add', { feature, id: 1 });
mesh('display mesh after');
