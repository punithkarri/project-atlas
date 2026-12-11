/**
 * PROJECT ATLAS — Persistent Engineering Black Box (Level 2)
 *
 * Works identically in Node.js (cli/validate.js) and the browser dashboard (apps/dashboard).
 * Reads canonical handover knowledge from `candidate/black-box/handover.json` and
 * persists supplemental runtime records to `candidate/black-box/notes_runtime.json`
 * (or `/api/black-box` in the browser).
 */

const FALLBACK_HANDOVER = {
  schemaVersion: '1.0.0',
  system: 'PROJECT ATLAS — ATLAS-6R Cell 04',
  verifiedFacts: [
    {
      id: 'FACT-04',
      status: 'VERIFIED',
      category: 'speed_limit',
      claim: 'Valid speedScale range is [0.05, 1.0] inclusive (packages/robot-model/index.js).',
      evidence: { recordIds: ['REC-02'], sourceFile: 'packages/robot-model/index.js', lines: '110-115' },
    },
    {
      id: 'FACT-06',
      status: 'VERIFIED',
      category: 'fault_recovery',
      claim: 'REC-06 and MC-412 confirm first-attempt failure is GRIPPER_SLIP_FAULT, resolved by openGripper() + retry.',
      evidence: { recordIds: ['REC-06', 'MC-412'], sourceFile: 'packages/simulation-engine/index.js', lines: '917-936' },
    },
  ],
  contradictedOrOutdatedClaims: [
    {
      id: 'FALSE-01',
      status: 'OUTDATED',
      recordId: '01_shift_alpha_log.md',
      originalClaim: 'baffle_main is 0.28 m tall; z=0.36 m clears any central barrier.',
      reality: 'Outdated per MC-412: central barrier is now 0.42 m tall.',
    },
    {
      id: 'FALSE-02',
      status: 'CONTRADICTED',
      recordId: 'REC-02',
      originalClaim: 'Never exceed speedScale 0.80.',
      reality: 'Contradicted by packages/robot-model/index.js: maxSpeedScale is 1.0.',
    },
    {
      id: 'FALSE-03',
      status: 'MISDIAGNOSED',
      recordId: '05_shift_beta_contradiction.md',
      originalClaim: 'Rewrite packages/kinematics/index.js for IK inaccuracy.',
      reality: 'Misdiagnosed per REC-06 (06_raw_fault_trace.json): IK was accurate (dXY=9.4mm); fault was GRIPPER_SLIP_FAULT.',
    },
  ],
  workcellChanges: [],
  openQuestions: [],
  nextActions: [],
};

const isNode = typeof process !== 'undefined' && Boolean(process.versions?.node);

async function loadCanonicalHandover() {
  if (isNode) {
    try {
      const fs = await import('node:fs');
      const path = await import('node:path');
      const { fileURLToPath } = await import('node:url');
      const dir = path.dirname(fileURLToPath(import.meta.url));
      const handoverPath = path.join(dir, 'handover.json');
      if (!fs.existsSync(handoverPath)) {
        return { ok: false, error: 'Missing handover.json; using fallback.', data: FALLBACK_HANDOVER };
      }
      const raw = fs.readFileSync(handoverPath, 'utf8');
      const parsed = JSON.parse(raw);
      if (!parsed || !Array.isArray(parsed.verifiedFacts) || !Array.isArray(parsed.contradictedOrOutdatedClaims)) {
        return { ok: false, error: 'Corrupted handover.json schema; using fallback.', data: FALLBACK_HANDOVER };
      }
      return { ok: true, data: parsed };
    } catch (err) {
      return { ok: false, error: `Failed reading handover.json: ${err.message}`, data: FALLBACK_HANDOVER };
    }
  }

  // Browser dashboard via Vite URL resolution (respects apps/dashboard root)
  try {
    const url = new URL('./handover.json', import.meta.url).href;
    const resp = await fetch(url);
    if (resp.ok) {
      const parsed = await resp.json();
      return { ok: true, data: parsed };
    }
  } catch {
    // Use embedded fallback
  }
  return { ok: true, data: FALLBACK_HANDOVER };
}

async function loadRuntimeEntries() {
  if (isNode) {
    try {
      const fs = await import('node:fs');
      const path = await import('node:path');
      const { fileURLToPath } = await import('node:url');
      const dir = path.dirname(fileURLToPath(import.meta.url));
      const runtimePath = path.join(dir, 'data.json');
      if (!fs.existsSync(runtimePath)) return [];
      const parsed = JSON.parse(fs.readFileSync(runtimePath, 'utf8'));
      return Array.isArray(parsed?.entries) ? parsed.entries : [];
    } catch {
      return [];
    }
  }
  try {
    const resp = await fetch('/api/black-box');
    const json = await resp.json();
    return Array.isArray(json?.data?.entries) ? json.data.entries : [];
  } catch {
    return [];
  }
}

export const BLACK_BOX_STATUS = {
  implemented: true,
  format: 'handover.json + handover.md + store.js + lookup.py',
  message: 'Level 2 Black Box handover active with verified facts, contradicted claims, and citations.',
};

export async function saveEntry(entry) {
  if (!entry || typeof entry !== 'object') {
    return { ok: false, implemented: true, message: 'Entry must be a non-null object.' };
  }
  const normalized = {
    id: entry.id || `NOTE-${Date.now()}`,
    timestamp: new Date().toISOString(),
    ...entry,
  };
  const existing = await loadRuntimeEntries();
  const updated = [...existing, normalized];

  if (isNode) {
    const fs = await import('node:fs');
    const path = await import('node:path');
    const { fileURLToPath } = await import('node:url');
    const dir = path.dirname(fileURLToPath(import.meta.url));
    const runtimePath = path.join(dir, 'data.json');
    fs.writeFileSync(runtimePath, JSON.stringify({ entries: updated }, null, 2), 'utf8');
    return { ok: true, implemented: true, entry: normalized, totalRuntimeEntries: updated.length };
  }

  try {
    await fetch('/api/black-box', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ entries: updated }),
    });
    return { ok: true, implemented: true, entry: normalized, totalRuntimeEntries: updated.length };
  } catch (err) {
    return { ok: false, implemented: true, message: err.message };
  }
}

export async function listEntries() {
  const loaded = await loadCanonicalHandover();
  const data = loaded.data;
  const runtimeEntries = await loadRuntimeEntries();
  const entries = [
    ...(data.verifiedFacts || []),
    ...(data.contradictedOrOutdatedClaims || []),
    ...(data.workcellChanges || []),
    ...runtimeEntries,
  ];
  return {
    ok: true,
    implemented: true,
    degraded: !loaded.ok,
    warning: loaded.ok ? null : loaded.error,
    counts: {
      verifiedFacts: (data.verifiedFacts || []).length,
      contradictedOrOutdated: (data.contradictedOrOutdatedClaims || []).length,
      workcellChanges: (data.workcellChanges || []).length,
      runtimeNotes: runtimeEntries.length,
    },
    entries,
  };
}

export async function queryEntries(query = {}) {
  const list = await listEntries();
  const qText = String(query.keyword || query.q || '').toLowerCase().trim();
  const qStatus = String(query.status || '').toUpperCase().trim();
  const qCategory = String(query.category || '').toLowerCase().trim();

  const filtered = list.entries.filter((item) => {
    if (qStatus && String(item.status || '').toUpperCase() !== qStatus) return false;
    if (qCategory && String(item.category || '').toLowerCase() !== qCategory) return false;
    if (qText && !JSON.stringify(item).toLowerCase().includes(qText)) return false;
    return true;
  });

  return { ok: true, implemented: true, count: filtered.length, entries: filtered };
}

export async function exportHandover() {
  const loaded = await loadCanonicalHandover();
  const data = loaded.data;
  return {
    ok: true,
    implemented: true,
    degraded: !loaded.ok,
    system: data.system,
    activeController: data.activeController || null,
    physicalLimits: data.physicalLimits || null,
    workcellChanges: data.workcellChanges || [],
    verifiedFacts: data.verifiedFacts || [],
    contradictedOrOutdatedClaims: data.contradictedOrOutdatedClaims || [],
    openQuestions: data.openQuestions || [],
    nextActions: data.nextActions || [],
  };
}
