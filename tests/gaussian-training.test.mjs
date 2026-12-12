import assert from 'node:assert/strict';
import test from 'node:test';
import { trainingSamples } from '../spatial-workbench.mjs';

test('training uses only completed poses including launch and the latest arrival', () => {
  const samples = Array.from({ length: 50 }, (_, i) => ({ timeSeconds: i / 2, pose: { id: i } }));
  assert.deepEqual(trainingSamples(samples, 0), [{ observationId: 0, pose: samples[0].pose }]);
  assert.deepEqual(trainingSamples(samples, 1.4999999).map(s => s.observationId), [0, 1, 2]);
  const selected = trainingSamples(samples, 18);
  assert.deepEqual(selected.map(s => s.observationId), Array.from({ length: 13 }, (_, i) => i * 3));
  for (const { observationId, pose } of selected) assert.equal(pose, samples[observationId].pose);
});
