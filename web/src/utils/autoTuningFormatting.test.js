import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  formatRecipeValueTransition,
  formatRecommendationGrindCard,
  grinderCompactPositionText,
  grinderSettingValueText,
} from './autoTuningFormatting.js';

test('grinderCompactPositionText and grinderSettingValueText format absolute, relative, and empty states', () => {
  assert.equal(grinderCompactPositionText({ current_absolute_step: 24 }), 'Setting 24.0');
  assert.equal(grinderSettingValueText({ current_absolute_step: 24 }), '24.0');

  assert.equal(grinderCompactPositionText({ current_relative_step: -1.5 }), '-1.5 steps');
  assert.equal(grinderSettingValueText({ current_relative_step: -1.5 }), '-1.5 ref');

  assert.equal(grinderCompactPositionText({ current_relative_step: 0 }), '+0.0 steps');
  assert.equal(grinderCompactPositionText(null), 'No position');
  assert.equal(grinderSettingValueText({ current_absolute_step: Number.NaN }), null);
});

test('formatRecipeValueTransition distinguishes keep vs before->after moves and rejects invalid numbers', () => {
  assert.deepEqual(
    formatRecipeValueTransition(21.3, 20.8, { digits: 1, suffix: ' g', eps: 0.05 }),
    { text: '21.3 → 20.8 g', changed: true, sublabel: '-0.5 g' },
  );
  assert.deepEqual(
    formatRecipeValueTransition(21.3, 21.32, { digits: 1, suffix: ' g', eps: 0.05 }),
    { text: '21.3 g', changed: false, sublabel: 'Keep current' },
  );
  assert.deepEqual(
    formatRecipeValueTransition(undefined, 38.5, { digits: 1, suffix: ' g' }),
    { text: '38.5 g', changed: false, sublabel: '' },
  );
  assert.deepEqual(
    formatRecipeValueTransition(21.3, Number.NaN, { digits: 1, suffix: ' g' }),
    { text: '-', changed: false, sublabel: '' },
  );
});

test('formatRecommendationGrindCard formats hardware transitions, holds, relative steps, and saved recommendations', () => {
  assert.deepEqual(
    formatRecommendationGrindCard({
      currentAbsoluteStep: 24,
      projectedAbsoluteStep: 23,
      grindDeltaStepsFromCurrent: -1,
    }),
    { text: '24.0 → 23.0', changed: true, sublabel: '-1.0 steps' },
  );
  assert.deepEqual(
    formatRecommendationGrindCard({
      currentAbsoluteStep: 24,
      projectedAbsoluteStep: 24,
      grindDeltaStepsFromCurrent: 0,
    }),
    { text: '24.0', changed: false, sublabel: 'Keep current' },
  );
  assert.deepEqual(
    formatRecommendationGrindCard({
      projectedRelativeStepFromReference: -1.5,
      grindDeltaStepsFromCurrent: -0.5,
    }),
    { text: '-1.0 → -1.5 rel.', changed: true, sublabel: '-0.5 steps' },
  );
  assert.deepEqual(
    formatRecommendationGrindCard({ saved: true, projectedAbsoluteStep: 23.5 }),
    { text: '23.5', changed: false, sublabel: 'Saved target' },
  );
  assert.deepEqual(formatRecommendationGrindCard(null, { current_absolute_step: 24 }), {
    text: '24.0',
    changed: false,
    sublabel: '',
  });
});
