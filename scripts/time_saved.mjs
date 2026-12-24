// A measurement: times reading a saved STEP import back as WebAssembly in Node, step by step, as a fresh browser instance would
// do it. `examples/saved_times.rs` in the kernel writes the bytes; gzip them for the browser's own decompression to be timed.
//
// cargo build --profile wasm --target wasm32-unknown-unknown -p coreshape --example saved_wasm
// node scripts/time_saved.mjs <saved_wasm.wasm> <saved.bin or saved.bin.gz> [steps to leave out, by commas] [saved meshes]
import { readFileSync } from 'node:fs';
const [wasmPath, path, skip = '', meshes] = process.argv.slice(2);
const { instance } = await WebAssembly.instantiate(readFileSync(wasmPath), {});
const x = instance.exports;
const mb = () => (x.memory.buffer.byteLength / 1048576).toFixed(0);
async function time(what, f) {
  const [t, c] = [performance.now(), process.cpuUsage()];
  const got = await f();
  const used = process.cpuUsage(c);
  console.log(`${what}: ${((performance.now() - t) / 1000).toFixed(2)} s by the clock, ${((used.user + used.system) / 1e6).toFixed(2)} s of cores, memory ${mb()} MB, gives ${typeof got === 'number' ? got : got.length}`);
  return got;
}
async function bring(from) {
  let bytes = readFileSync(from);
  if (from.endsWith('.gz')) {
    bytes = await time('decompressing', async () => new Uint8Array(await new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer()));
  }
  await time('copying the bytes in', () => {
    const p = x.room(bytes.length) >>> 0;
    new Uint8Array(x.memory.buffer, p, bytes.length).set(bytes);
    return bytes.length;
  });
}
await bring(path);
for (const step of ['sum', 'solids', 'let_go_of_bytes', 'place', 'whole', 'bounds', 'meshes', 'buffers', 'check', 'measure']) {
  if (skip.split(',').includes(step)) continue;
  if (step === 'meshes' && meshes) {
    await bring(meshes);
    await time('saved_meshes', () => x.saved_meshes() >>> 0);
    x.let_go_of_bytes();
  } else {
    await time(step, () => x[step]() >>> 0);
  }
}
