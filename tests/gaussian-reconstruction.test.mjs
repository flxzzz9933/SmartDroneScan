import assert from 'node:assert/strict';
import test from 'node:test';
import { parseGaussianPly } from '../gaussian-reconstruction.mjs';

const fields = ['x', 'y', 'z', 'f_dc_0', 'f_dc_1', 'f_dc_2', 'opacity', 'scale_0', 'scale_1', 'scale_2', 'rot_0', 'rot_1', 'rot_2', 'rot_3'];
const vertex = [1, 2, 3, .5, 0, -.5, 0, Math.log(.5), Math.log(.25), 0, 1, 0, 0, 0];

function fixture(columns, values, format = 'binary_little_endian') {
  const text = ['ply', `format ${format} 1.0`, 'element vertex 1', ...columns.map((field) => `property float ${field}`), 'end_header', ''];
  const header = new TextEncoder().encode(text.join('\n'));
  const bytes = new Uint8Array(header.byteLength + 4 * values.length);
  bytes.set(header);
  const reader = new DataView(bytes.buffer);
  values.forEach((value, slot) => reader.setFloat32(header.byteLength + slot * 4, value, true));
  return bytes.buffer;
}

test('standard Gaussian PLY decodes anisotropy, opacity, SH base color and Z-up rotations', () => {
  const data = fixture(fields, vertex);
  const { count, values, min, max } = parseGaussianPly(data);
  assert.equal(count, 1);
  assert.deepEqual(min, [1, 2, 3]);
  assert.deepEqual(max, min);
  const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-6);
  assert.deepEqual([...values.slice(3, 6)], [.5, .25, 1]);
  near(values[10], .5 + .5 * .28209479177387814);
  near(values[13], .5);
  const aligned = parseGaussianPly(data, { upAxis: 'Z' });
  assert.deepEqual(aligned.min, [1, 3, -2]);
  near(aligned.values[6], -Math.SQRT1_2);
  near(aligned.values[9], Math.SQRT1_2);
});

test('the Gaussian import rejects ordinary point PLY, ASCII exports and truncated data', () => {
  assert.throws(() => parseGaussianPly(fixture(['x', 'y', 'z'], vertex.slice(0, 3))), /needs Gaussian scales/);
  assert.throws(() => parseGaussianPly(fixture(fields, vertex, 'ascii')), /binary little-endian/);
  assert.throws(() => parseGaussianPly(fixture(fields, vertex.slice(0, -1))), /vertex data is incomplete/);
});
