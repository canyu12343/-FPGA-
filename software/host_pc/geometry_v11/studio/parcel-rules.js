(function (root, factory) {
  'use strict';
  const api = factory();
  if (typeof module !== 'undefined' && module.exports) {
    module.exports = api;
  }
  if (typeof globalThis !== 'undefined') {
    globalThis.OmniParcelRules = api;
  } else if (root) {
    root.OmniParcelRules = api;
  }
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const MAX_DIM_MM = 10000;
  const MAX_CLEARANCE_MM = 1000;
  const MAX_DIVISOR = 1000000;

  const PERMS = [
    [0, 1, 2],
    [0, 2, 1],
    [1, 0, 2],
    [1, 2, 0],
    [2, 0, 1],
    [2, 1, 0],
  ];

  function hasOwn(obj, key) {
    return Object.prototype.hasOwnProperty.call(obj, key);
  }

  function normalizeZero(n) {
    return n === 0 ? 0 : n;
  }

  function assertPlainObject(value, label) {
    if (value === null || typeof value !== 'object' || Array.isArray(value)) {
      throw new Error(label + ' must be a plain object');
    }
  }

  function assertPositiveFinite(value, label, max) {
    if (typeof value !== 'number' || !Number.isFinite(value) || value <= 0) {
      throw new Error(label + ' must be a finite positive number');
    }
    if (value > max) {
      throw new Error(label + ' exceeds upper bound (' + max + ')');
    }
    return value;
  }

  function assertNonNegativeFinite(value, label, max) {
    if (typeof value !== 'number' || !Number.isFinite(value) || value < 0) {
      throw new Error(label + ' must be a finite non-negative number');
    }
    if (value > max) {
      throw new Error(label + ' exceeds upper bound (' + max + ')');
    }
    return normalizeZero(value);
  }

  function validateTriple(value, label, max) {
    if (!Array.isArray(value) || value.length !== 3) {
      throw new Error(label + ' must be an array of 3 numbers');
    }
    return [
      assertPositiveFinite(value[0], label + '[0]', max),
      assertPositiveFinite(value[1], label + '[1]', max),
      assertPositiveFinite(value[2], label + '[2]', max),
    ];
  }

  function validateConfig(config) {
    assertPlainObject(config, 'config');

    if (!hasOwn(config, 'divisor')) {
      throw new Error('config.divisor is required');
    }
    if (!hasOwn(config, 'clearance')) {
      throw new Error('config.clearance is required');
    }
    if (!hasOwn(config, 'limits')) {
      throw new Error('config.limits is required');
    }
    if (!hasOwn(config, 'bins')) {
      throw new Error('config.bins is required');
    }

    const divisor = assertPositiveFinite(config.divisor, 'config.divisor', MAX_DIVISOR);
    const clearance = assertNonNegativeFinite(config.clearance, 'config.clearance', MAX_CLEARANCE_MM);
    const limits = validateTriple(config.limits, 'config.limits', MAX_DIM_MM);

    if (!Array.isArray(config.bins)) {
      throw new Error('config.bins must be an array');
    }

    const bins = [];
    for (let i = 0; i < config.bins.length; i += 1) {
      const bin = config.bins[i];
      const prefix = 'config.bins[' + i + ']';
      assertPlainObject(bin, prefix);
      if (!hasOwn(bin, 'id') || typeof bin.id !== 'string' || bin.id.trim().length === 0) {
        throw new Error(prefix + '.id must be a non-empty string');
      }
      if (!hasOwn(bin, 'inner')) {
        throw new Error(prefix + '.inner is required');
      }
      bins.push({
        id: bin.id,
        inner: validateTriple(bin.inner, prefix + '.inner', MAX_DIM_MM),
        index: i,
      });
    }

    for (const key of ['upright', 'rankedLimits']) {
      if (hasOwn(config, key) && typeof config[key] !== 'boolean') {
        throw new Error(key + ' must be a boolean');
      }
    }
    return { divisor, clearance, limits, bins,
      upright: config.upright === true, ranked: config.rankedLimits === true };
  }

  function fitBin(dims, inner, clearance, upright) {
    const pad = 2 * clearance;
    // A decimal boundary may miss zero by a few binary ulps. Never round
    // physical dimensions or allow a measurable negative clearance.
    const slack = (inside, side) => {
      const gap = inside - side - pad;
      return Math.abs(gap) <= 8 * Number.EPSILON * Math.max(inside, side, pad) ? 0 : gap;
    };
    let bestOriented = null;
    let bestSlack = null;
    let bestMinSlack = -Infinity;

    for (let i = 0; i < PERMS.length; i += 1) {
      const p = PERMS[i];
      if (upright && p[2] !== 2) continue;
      const o0 = dims[p[0]];
      const o1 = dims[p[1]];
      const o2 = dims[p[2]];

      const s0 = slack(inner[0], o0);
      const s1 = slack(inner[1], o1);
      const s2 = slack(inner[2], o2);

      if (s0 >= 0 && s1 >= 0 && s2 >= 0) {
        const minSlack = Math.min(s0, s1, s2);
        if (minSlack > bestMinSlack) {
          bestMinSlack = minSlack;
          bestOriented = [o0, o1, o2];
          bestSlack = [normalizeZero(s0), normalizeZero(s1), normalizeZero(s2)];
        }
      }
    }

    if (bestOriented === null) {
      return null;
    }

    return {
      oriented: bestOriented,
      slack: bestSlack,
    };
  }

  function evaluate(dims, config) {
    const rawDims = validateTriple(dims, 'dims', MAX_DIM_MM);
    const cfg = validateConfig(config);

    const rawVolume = rawDims[0] * rawDims[1] * rawDims[2];
    const volumeL = rawVolume / 1000000;
    const volumeKg = rawVolume / (1000 * cfg.divisor);

    // Shipping limits and orientation through a physical gate are separate.
    // Preserve the original axis-indexed limits for non-workstation callers.
    const checked = cfg.ranked ? [...rawDims].sort((a,b)=>b-a) : rawDims;
    const oversize =
      checked[0] > cfg.limits[0] ||
      checked[1] > cfg.limits[1] ||
      checked[2] > cfg.limits[2];

    const candidates = [];
    for (let i = 0; i < cfg.bins.length; i += 1) {
      const bin = cfg.bins[i];
      const fit = fitBin(rawDims, bin.inner, cfg.clearance, cfg.upright);
      if (fit !== null) {
        const innerVolume = bin.inner[0] * bin.inner[1] * bin.inner[2];
        const rawFill = rawVolume / innerVolume;
        const fill = rawFill > 1 ? 1 : rawFill;
        candidates.push({
          id: bin.id,
          inner: [bin.inner[0], bin.inner[1], bin.inner[2]],
          oriented: fit.oriented,
          slack: fit.slack,
          fill: fill,
          _innerVolume: innerVolume,
          _index: bin.index,
        });
      }
    }

    candidates.sort(function (a, b) {
      if (a._innerVolume !== b._innerVolume) {
        return a._innerVolume - b._innerVolume;
      }
      if (a.id < b.id) return -1;
      if (a.id > b.id) return 1;
      return a._index - b._index;
    });

    const choices = candidates.map(function (c) {
      return {
        id: c.id,
        inner: c.inner,
        oriented: c.oriented,
        slack: c.slack,
        fill: c.fill,
      };
    });

    return {
      volumeL: volumeL,
      volumeKg: volumeKg,
      oversize: oversize,
      best: choices.length > 0 ? choices[0] : null,
      choices: choices,
    };
  }

  return {
    evaluate: evaluate,
  };
});
