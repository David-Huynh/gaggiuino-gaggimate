import { grinderSettingTransition } from './grinderRecommendation.js';

function finiteNumber(value) {
  if (value === '' || value === null || value === undefined) {
    return undefined;
  }
  const parsed = Number(value);
  return Number.isFinite(parsed) ? parsed : undefined;
}

function signedDecimal(value, digits = 1) {
  return `${value >= 0 ? '+' : ''}${value.toFixed(digits)}`;
}

export function grinderSettingValueText(grinder) {
  const absolute = finiteNumber(grinder?.current_absolute_step);
  if (absolute !== undefined) {
    return absolute.toFixed(1);
  }
  const relative = finiteNumber(grinder?.current_relative_step);
  if (relative !== undefined) {
    return `${signedDecimal(relative, 1)} ref`;
  }
  return null;
}

export function grinderCompactPositionText(grinder) {
  const absolute = finiteNumber(grinder?.current_absolute_step);
  if (absolute !== undefined) {
    return `Setting ${absolute.toFixed(1)}`;
  }
  const relative = finiteNumber(grinder?.current_relative_step);
  if (relative !== undefined) {
    return `${signedDecimal(relative, 1)} steps`;
  }
  return 'No position';
}

export function formatRecipeValueTransition(
  before,
  after,
  { digits = 1, suffix = '', eps = 0.05 } = {},
) {
  const next = finiteNumber(after);
  if (next === undefined) {
    return { text: '-', changed: false, sublabel: '' };
  }
  const prev = finiteNumber(before);
  if (prev === undefined) {
    return { text: `${next.toFixed(digits)}${suffix}`, changed: false, sublabel: '' };
  }
  const delta = next - prev;
  if (Math.abs(delta) < eps) {
    return {
      text: `${next.toFixed(digits)}${suffix}`,
      changed: false,
      sublabel: 'Keep current',
    };
  }
  return {
    text: `${prev.toFixed(digits)} → ${next.toFixed(digits)}${suffix}`,
    changed: true,
    sublabel: `${signedDecimal(delta, digits)}${suffix}`,
  };
}

export function formatRecommendationGrindCard(recommendation, activeGrinder = null) {
  if (!recommendation) {
    return { text: grinderSettingValueText(activeGrinder) || '-', changed: false, sublabel: '' };
  }
  if (recommendation.saved) {
    const abs = finiteNumber(recommendation.projectedAbsoluteStep);
    if (abs !== undefined) {
      return { text: abs.toFixed(1), changed: false, sublabel: 'Saved target' };
    }
    const rel = finiteNumber(recommendation.projectedRelativeStepFromReference);
    if (rel !== undefined) {
      return {
        text: `${signedDecimal(rel, 1)} ref`,
        changed: false,
        sublabel: 'Saved target',
      };
    }
    return { text: '-', changed: false, sublabel: '' };
  }

  const transition = grinderSettingTransition({
    currentAbsoluteStep: recommendation.currentAbsoluteStep,
    projectedAbsoluteStep: recommendation.projectedAbsoluteStep,
    projectedRelativeStep: recommendation.projectedRelativeStepFromReference,
    deltaSteps: recommendation.grindDeltaStepsFromCurrent,
  });
  if (!transition) {
    return { text: grinderSettingValueText(activeGrinder) || '-', changed: false, sublabel: '' };
  }

  const delta = transition.projected - transition.current;
  if (Math.abs(delta) < 0.05) {
    return {
      text: transition.absolute
        ? transition.projected.toFixed(1)
        : `${signedDecimal(transition.projected, 1)} ref`,
      changed: false,
      sublabel: 'Keep current',
    };
  }
  return {
    text: `${transition.current.toFixed(1)} → ${transition.projected.toFixed(1)}${transition.absolute ? '' : ' rel.'}`,
    changed: true,
    sublabel: `${signedDecimal(delta, 1)} steps`,
  };
}
