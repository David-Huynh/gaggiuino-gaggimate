import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  AUTO_TUNING_MODES,
  autoTuningModeLabel,
  availableAutoTuningModes,
  modeFlags,
  needsLiveAssistConfirm,
  nextAutoTuningMode,
  resolveAutoTuningMode,
} from './autoTuningModes.js';

test('on-board with bean cycles Off -> Dial-In -> Both -> Live Assist -> Off', () => {
  const ctx = { hasOnBoard: true, hasBeanContext: true };
  assert.deepEqual(availableAutoTuningModes(ctx), [
    AUTO_TUNING_MODES.OFF,
    AUTO_TUNING_MODES.DIAL_IN,
    AUTO_TUNING_MODES.BOTH,
    AUTO_TUNING_MODES.LIVE_ASSIST,
  ]);

  let mode = AUTO_TUNING_MODES.OFF;
  mode = nextAutoTuningMode(mode, ctx);
  assert.equal(mode, AUTO_TUNING_MODES.DIAL_IN);
  assert.equal(needsLiveAssistConfirm(AUTO_TUNING_MODES.OFF, mode), false);

  const prev = mode;
  mode = nextAutoTuningMode(mode, ctx);
  assert.equal(mode, AUTO_TUNING_MODES.BOTH);
  assert.equal(needsLiveAssistConfirm(prev, mode), true);

  mode = nextAutoTuningMode(mode, ctx);
  assert.equal(mode, AUTO_TUNING_MODES.LIVE_ASSIST);
  assert.equal(needsLiveAssistConfirm(AUTO_TUNING_MODES.BOTH, mode), false);

  mode = nextAutoTuningMode(mode, ctx);
  assert.equal(mode, AUTO_TUNING_MODES.OFF);
  assert.equal(needsLiveAssistConfirm(AUTO_TUNING_MODES.LIVE_ASSIST, mode), false);
});

test('on-board without bean context still allows Assist-Only cycling Off <-> Live Assist', () => {
  const ctx = { hasOnBoard: true, hasBeanContext: false };
  assert.deepEqual(availableAutoTuningModes(ctx), [
    AUTO_TUNING_MODES.OFF,
    AUTO_TUNING_MODES.LIVE_ASSIST,
  ]);
  const next = nextAutoTuningMode(AUTO_TUNING_MODES.OFF, ctx);
  assert.equal(next, AUTO_TUNING_MODES.LIVE_ASSIST);
  assert.equal(needsLiveAssistConfirm(AUTO_TUNING_MODES.OFF, next), true);
  assert.equal(nextAutoTuningMode(next, ctx), AUTO_TUNING_MODES.OFF);
  assert.equal(needsLiveAssistConfirm(next, AUTO_TUNING_MODES.OFF), false);
});

test('off-board provider cycles Off <-> Dial-In only and ignores Live Assist flag', () => {
  assert.equal(
    resolveAutoTuningMode({ dialInEnabled: false, liveAssistEnabled: true, hasOnBoard: false }),
    AUTO_TUNING_MODES.OFF,
  );
  assert.deepEqual(availableAutoTuningModes({ hasOnBoard: false, hasBeanContext: true }), [
    AUTO_TUNING_MODES.OFF,
    AUTO_TUNING_MODES.DIAL_IN,
  ]);
  assert.deepEqual(availableAutoTuningModes({ hasOnBoard: false, hasBeanContext: false }), [
    AUTO_TUNING_MODES.OFF,
  ]);
});

test('mode flags and labels round-trip cleanly across all four states', () => {
  const pairs = [
    [AUTO_TUNING_MODES.OFF, 'Off', { dialInEnabled: false, liveAssistEnabled: false }],
    [AUTO_TUNING_MODES.DIAL_IN, 'Dial-In', { dialInEnabled: true, liveAssistEnabled: false }],
    [AUTO_TUNING_MODES.BOTH, 'Both', { dialInEnabled: true, liveAssistEnabled: true }],
    [AUTO_TUNING_MODES.LIVE_ASSIST, 'Live Assist', { dialInEnabled: false, liveAssistEnabled: true }],
  ];
  for (const [mode, label, flags] of pairs) {
    assert.equal(autoTuningModeLabel(mode), label);
    assert.deepEqual(modeFlags(mode), flags);
    assert.equal(resolveAutoTuningMode({ ...flags, hasOnBoard: true }), mode);
  }
});
