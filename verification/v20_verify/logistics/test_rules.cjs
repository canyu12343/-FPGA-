'use strict';

const assert = require('node:assert/strict');
const path = require('node:path');

const modulePath = path.resolve(
  __dirname,
  '../../../software/host_pc/geometry_v11/studio/parcel-rules.js'
);
const rules = require(modulePath);

const BASE_CONFIG = {
  divisor: 6000,
  clearance: 5,
  limits: [600, 400, 400],
  bins: [
    { id: 'L', inner: [400, 300, 200] },
    { id: 'S', inner: [200, 150, 100] },
    { id: 'M', inner: [300, 200, 150] },
  ],
};

function approxEqual(actual, expected, eps = 1e-12) {
  assert.ok(
    Math.abs(actual - expected) <= eps,
    `Expected ${actual} to be within ${eps} of ${expected}`
  );
}

let passed = 0;
function test(name, fn) {
  fn();
  passed += 1;
  console.log(`PASS: ${name}`);
}

test('Node module.exports and globalThis.OmniParcelRules share identical interface', () => {
  assert.equal(typeof rules.evaluate, 'function');
  assert.equal(globalThis.OmniParcelRules, rules);
  assert.equal(typeof globalThis.OmniParcelRules.evaluate, 'function');
});

test('basic calculation, volumeL, volumeKg, best and choices ordering', () => {
  const res = rules.evaluate([180, 120, 80], BASE_CONFIG);
  approxEqual(res.volumeL, (180 * 120 * 80) / 1e6);
  approxEqual(res.volumeKg, (180 * 120 * 80) / (1000 * 6000));
  assert.equal(res.oversize, false);
  assert.deepEqual(
    res.choices.map((c) => c.id),
    ['S', 'M', 'L']
  );
  assert.deepEqual(res.best, res.choices[0]);
  assert.deepEqual(res.best.inner, [200, 150, 100]);
  assert.deepEqual(res.best.oriented, [180, 120, 80]);
  assert.deepEqual(res.best.slack, [10, 20, 10]);
  approxEqual(res.best.fill, (180 * 120 * 80) / (200 * 150 * 100));
});

test('rotation permutes all 3 axes to fit inner box', () => {
  const cfg = {
    divisor: 6000,
    clearance: 5,
    limits: [600, 400, 400],
    bins: [{ id: 'R', inner: [100, 200, 150] }],
  };
  const res = rules.evaluate([140, 90, 190], cfg);
  assert.equal(res.oversize, false);
  assert.notEqual(res.best, null);
  assert.equal(res.best.id, 'R');
  assert.deepEqual(res.best.inner, [100, 200, 150]);
  assert.deepEqual(res.best.oriented, [90, 190, 140]);
  assert.deepEqual(res.best.slack, [0, 0, 0]);
  assert.ok(res.best.fill > 0 && res.best.fill <= 1);
});

test('clearance boundary inclusive and zero clearance allowed', () => {
  const exactZero = rules.evaluate([200, 150, 100], {
    divisor: 5000,
    clearance: 0,
    limits: [200, 150, 100],
    bins: [{ id: 'EXACT', inner: [200, 150, 100] }],
  });
  assert.equal(exactZero.oversize, false);
  assert.notEqual(exactZero.best, null);
  assert.deepEqual(exactZero.best.slack, [0, 0, 0]);
  assert.equal(exactZero.best.fill, 1);

  const exactWithClearance = rules.evaluate([190, 140, 90], {
    divisor: 6000,
    clearance: 5,
    limits: [600, 400, 400],
    bins: [{ id: 'S', inner: [200, 150, 100] }],
  });
  assert.notEqual(exactWithClearance.best, null);
  assert.deepEqual(exactWithClearance.best.slack, [0, 0, 0]);

  const overByEpsilon = rules.evaluate([190.001, 140, 90], {
    divisor: 6000,
    clearance: 5,
    limits: [600, 400, 400],
    bins: [{ id: 'S', inner: [200, 150, 100] }],
  });
  assert.equal(overByEpsilon.oversize, false);
  assert.equal(overByEpsilon.best, null);
  assert.deepEqual(overByEpsilon.choices, []);
});

test('precision for decimal dimensions and divisor', () => {
  const res = rules.evaluate([123.4, 56.7, 89.1], {
    divisor: 5000,
    clearance: 2.5,
    limits: [600, 400, 400],
    bins: [{ id: 'D', inner: [130, 62, 95] }],
  });
  const vol = 123.4 * 56.7 * 89.1;
  approxEqual(res.volumeL, vol / 1e6);
  approxEqual(res.volumeKg, vol / 5000000);
  assert.notEqual(res.best, null);
  approxEqual(res.best.slack[0], 130 - 123.4 - 5);
  approxEqual(res.best.slack[1], 62 - 56.7 - 5);
  approxEqual(res.best.slack[2], 95 - 89.1 - 5);
  approxEqual(res.best.fill, vol / (130 * 62 * 95));
});

test('oversize checks original three sides independently of fitting', () => {
  // Exceeds limits[1] (400), even though rotated [450, 300, 200] fits in BIG bin
  const oversizeButFits = rules.evaluate([300, 450, 200], {
    divisor: 6000,
    clearance: 5,
    limits: [600, 400, 400],
    bins: [{ id: 'BIG', inner: [500, 400, 300] }],
  });
  assert.equal(oversizeButFits.oversize, true);
  assert.notEqual(oversizeButFits.best, null);
  assert.equal(oversizeButFits.best.id, 'BIG');

  // Within limits, but no bin fits
  const notOversizeNoFit = rules.evaluate([500, 300, 200], {
    divisor: 6000,
    clearance: 5,
    limits: [600, 400, 400],
    bins: [{ id: 'TINY', inner: [200, 150, 100] }],
  });
  assert.equal(notOversizeNoFit.oversize, false);
  assert.equal(notOversizeNoFit.best, null);
  assert.deepEqual(notOversizeNoFit.choices, []);

  // Exceeds limits and no bin fits
  const oversizeNoFit = rules.evaluate([601, 100, 100], {
    divisor: 6000,
    clearance: 5,
    limits: [600, 400, 400],
    bins: [{ id: 'TINY', inner: [200, 150, 100] }],
  });
  assert.equal(oversizeNoFit.oversize, true);
  assert.equal(oversizeNoFit.best, null);

  // Exact limits boundary is NOT oversize
  const atLimit = rules.evaluate([600, 400, 400], {
    divisor: 6000,
    clearance: 5,
    limits: [600, 400, 400],
    bins: [],
  });
  assert.equal(atLimit.oversize, false);
  assert.equal(atLimit.best, null);
  assert.deepEqual(atLimit.choices, []);
});

test('deterministic tie-breaking by inner volume ascending then id ascending', () => {
  const cfg = {
    divisor: 6000,
    clearance: 0,
    limits: [600, 400, 400],
    bins: [
      { id: 'B2', inner: [200, 100, 100] }, // vol 2,000,000
      { id: 'A1', inner: [100, 200, 100] }, // vol 2,000,000
      { id: 'C0', inner: [100, 100, 150] }, // vol 1,500,000
      { id: 'A0', inner: [100, 100, 200] }, // vol 2,000,000
    ],
  };
  const r1 = rules.evaluate([80, 80, 80], cfg);
  const r2 = rules.evaluate([80, 80, 80], cfg);
  assert.deepEqual(
    r1.choices.map((c) => c.id),
    ['C0', 'A0', 'A1', 'B2']
  );
  assert.deepEqual(r1, r2);
  assert.equal(r1.best.id, 'C0');
});

test('empty bins returns empty choices and null best', () => {
  const res = rules.evaluate([100, 100, 100], {
    divisor: 6000,
    clearance: 5,
    limits: [600, 400, 400],
    bins: [],
  });
  assert.equal(res.oversize, false);
  assert.equal(res.best, null);
  assert.deepEqual(res.choices, []);
});

test('no unexpected fields (no fabricated rate, actual weight, carrier)', () => {
  const res = rules.evaluate([100, 100, 100], BASE_CONFIG);
  assert.deepEqual(Object.keys(res).sort(), [
    'best',
    'choices',
    'oversize',
    'volumeKg',
    'volumeL',
  ]);
  assert.deepEqual(Object.keys(res.best).sort(), [
    'fill',
    'id',
    'inner',
    'oriented',
    'slack',
  ]);
});

test('returned arrays are defensive copies', () => {
  const dims = [100, 100, 100];
  const cfg = {
    divisor: 6000,
    clearance: 5,
    limits: [600, 400, 400],
    bins: [{ id: 'S', inner: [200, 150, 120] }],
  };
  const res = rules.evaluate(dims, cfg);
  res.best.inner[0] = 9999;
  res.best.oriented[0] = 9999;
  assert.equal(cfg.bins[0].inner[0], 200);
  assert.equal(dims[0], 100);
});

test('strict validation rejects abnormal inputs', () => {
  const badDims = [
    null,
    undefined,
    '100,100,100',
    [100, 100],
    [100, 100, 100, 100],
    [0, 100, 100],
    [-1, 100, 100],
    [NaN, 100, 100],
    [Infinity, 100, 100],
    ['100', 100, 100],
    [10001, 100, 100],
  ];
  for (const d of badDims) {
    assert.throws(() => rules.evaluate(d, BASE_CONFIG), Error);
  }

  const badConfigs = [
    null,
    undefined,
    [],
    { clearance: 5, limits: [600, 400, 400], bins: [] }, // missing divisor
    { divisor: 6000, limits: [600, 400, 400], bins: [] }, // missing clearance
    { divisor: 6000, clearance: 5, bins: [] }, // missing limits
    { divisor: 6000, clearance: 5, limits: [600, 400, 400] }, // missing bins
    { divisor: 0, clearance: 5, limits: [600, 400, 400], bins: [] },
    { divisor: -6000, clearance: 5, limits: [600, 400, 400], bins: [] },
    { divisor: Infinity, clearance: 5, limits: [600, 400, 400], bins: [] },
    { divisor: 6000, clearance: -1, limits: [600, 400, 400], bins: [] },
    { divisor: 6000, clearance: NaN, limits: [600, 400, 400], bins: [] },
    { divisor: 6000, clearance: 1001, limits: [600, 400, 400], bins: [] },
    { divisor: 6000, clearance: 5, limits: [0, 400, 400], bins: [] },
    { divisor: 6000, clearance: 5, limits: [10001, 400, 400], bins: [] },
    { divisor: 6000, clearance: 5, limits: [600, 400], bins: [] },
    { divisor: 6000, clearance: 5, limits: [600, 400, 400], bins: 'not-array' },
    { divisor: 6000, clearance: 5, limits: [600, 400, 400], bins: [null] },
    { divisor: 6000, clearance: 5, limits: [600, 400, 400], bins: [{ id: '', inner: [100, 100, 100] }] },
    { divisor: 6000, clearance: 5, limits: [600, 400, 400], bins: [{ id: '   ', inner: [100, 100, 100] }] },
    { divisor: 6000, clearance: 5, limits: [600, 400, 400], bins: [{ id: 'A', inner: [100, 0, 100] }] },
    { divisor: 6000, clearance: 5, limits: [600, 400, 400], bins: [{ id: 'A', inner: [100, 100, 10001] }] },
    { divisor: 6000, clearance: 5, limits: [600, 400, 400], bins: [{ id: 'A' }] },
  ];
  for (const c of badConfigs) {
    assert.throws(() => rules.evaluate([100, 100, 100], c), Error);
  }
});

console.log(`ALL ${passed} TESTS PASSED`);
