export const AUTO_TUNING_MODES = {
  OFF: 'off',
  DIAL_IN: 'dial_in',
  BOTH: 'both',
  LIVE_ASSIST: 'live_assist',
};

export const LIVE_ASSIST_CONFIRM_MESSAGE =
  'Enable Live Assist? The controller will dynamically adjust pump pressure/flow within the ±2.5 bar / ±1.2 ml/s safety corridor during extraction.';

export function resolveAutoTuningMode({ dialInEnabled, liveAssistEnabled, hasOnBoard }) {
  const dialIn = !!dialInEnabled;
  const liveAssist = !!hasOnBoard && !!liveAssistEnabled;
  if (dialIn && liveAssist) return AUTO_TUNING_MODES.BOTH;
  if (dialIn) return AUTO_TUNING_MODES.DIAL_IN;
  if (liveAssist) return AUTO_TUNING_MODES.LIVE_ASSIST;
  return AUTO_TUNING_MODES.OFF;
}

/**
 * Cycle order follows the natural barista workflow:
 *   Off -> Dial-In -> Both -> Live Assist -> Off
 * so stepping down from Both -> Live Assist (hold recipe static) -> Off
 * never triggers a Live Assist arming confirmation.
 */
export function availableAutoTuningModes({ hasOnBoard, hasBeanContext }) {
  const modes = [AUTO_TUNING_MODES.OFF];
  if (hasBeanContext) {
    modes.push(AUTO_TUNING_MODES.DIAL_IN);
    if (hasOnBoard) {
      modes.push(AUTO_TUNING_MODES.BOTH);
    }
  }
  if (hasOnBoard) {
    modes.push(AUTO_TUNING_MODES.LIVE_ASSIST);
  }
  return modes;
}

export function nextAutoTuningMode(currentMode, { hasOnBoard, hasBeanContext }) {
  const modes = availableAutoTuningModes({ hasOnBoard, hasBeanContext });
  const idx = modes.indexOf(currentMode);
  return modes[(idx + 1) % modes.length];
}

export function modeFlags(mode) {
  switch (mode) {
    case AUTO_TUNING_MODES.BOTH:
      return { dialInEnabled: true, liveAssistEnabled: true };
    case AUTO_TUNING_MODES.DIAL_IN:
      return { dialInEnabled: true, liveAssistEnabled: false };
    case AUTO_TUNING_MODES.LIVE_ASSIST:
      return { dialInEnabled: false, liveAssistEnabled: true };
    case AUTO_TUNING_MODES.OFF:
    default:
      return { dialInEnabled: false, liveAssistEnabled: false };
  }
}

export function needsLiveAssistConfirm(fromMode, toMode) {
  return !modeFlags(fromMode).liveAssistEnabled && modeFlags(toMode).liveAssistEnabled;
}

export function autoTuningModeLabel(mode) {
  switch (mode) {
    case AUTO_TUNING_MODES.BOTH:
      return 'Both';
    case AUTO_TUNING_MODES.DIAL_IN:
      return 'Dial-In';
    case AUTO_TUNING_MODES.LIVE_ASSIST:
      return 'Live Assist';
    case AUTO_TUNING_MODES.OFF:
    default:
      return 'Off';
  }
}
