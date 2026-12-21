import {
  useCallback,
  useContext,
  useEffect,
  useLayoutEffect,
  useRef,
  useState,
} from 'preact/hooks';
import { FontAwesomeIcon } from '@fortawesome/react-fontawesome';
import { faGear } from '@fortawesome/free-solid-svg-icons/faGear';
import { faPlay } from '@fortawesome/free-solid-svg-icons/faPlay';
import { faPlus } from '@fortawesome/free-solid-svg-icons/faPlus';
import { faSave } from '@fortawesome/free-solid-svg-icons/faSave';
import { faTrashCan } from '@fortawesome/free-solid-svg-icons/faTrashCan';
import { Spinner } from '../../components/Spinner.jsx';
import { computed } from '@preact/signals';
import { ApiServiceContext, machine } from '../../services/ApiService.js';
import { LIVE_ASSIST_CONFIRM_MESSAGE } from '../../utils/autoTuningModes.js';
import {
  formatRecipeValueTransition,
  formatRecommendationGrindCard,
  grinderCompactPositionText,
  grinderSettingValueText,
} from '../../utils/autoTuningFormatting.js';
import { formatGrinderSettingTransition } from '../../utils/grinderRecommendation.js';
import {
  TASTE_LEVEL_LABELS,
  TASTE_LEVELS,
  TASTE_TAG_GROUPS,
  TASTE_TAG_LABELS,
} from '../../utils/tasteTags.js';

const connected = computed(() => machine.value.connected);

const PROMPTABLE_RECOMMENDATION_STATUSES = new Set(['', 'pending', 'shown']);
const PROVIDER_LABELS = {
  disabled: 'Disabled',
  off_board: 'Off-board EspressoRL',
  on_board: 'On-board',
};
const BALANCED_TASTE_GOAL = { schema_version: 1, mode: 'balanced', targets: {} };
const TASTE_GOAL_LEVELS = new Set(TASTE_LEVELS.slice(1));
const TASTE_GOAL_ATTRIBUTES = new Set(
  TASTE_TAG_GROUPS.flatMap(group => group.tags.map(tag => tag.value)),
);
const DEFAULT_RECIPE_DOMAIN = {
  grindRadiusSteps: 25,
  doseMinG: 16,
  doseMaxG: 20,
  targetOutputMinG: 15,
  targetOutputMaxG: 95,
};
const RECIPE_DOMAIN_ENVELOPE = {
  grind_radius_steps: [0.1, 1000],
  dose_min_g: [0.1, 100],
  dose_max_g: [0.1, 100],
  target_output_min_g: [0.1, 1000],
  target_output_max_g: [0.1, 1000],
};
const CPBO_COMPARISON_MODES = new Set(['best_incumbent', 'global_previous']);

function cpboComparisonMode(value) {
  return CPBO_COMPARISON_MODES.has(value) ? value : 'best_incumbent';
}

function normalizeTasteGoal(value) {
  if (
    !value ||
    typeof value !== 'object' ||
    value.schema_version !== 1 ||
    value.mode !== 'custom'
  ) {
    return { ...BALANCED_TASTE_GOAL, targets: {} };
  }
  const targets = {};
  for (const [attribute, level] of Object.entries(value.targets || {})) {
    if (TASTE_GOAL_ATTRIBUTES.has(attribute) && TASTE_GOAL_LEVELS.has(level)) {
      targets[attribute] = level;
    }
  }
  return Object.keys(targets).length
    ? { schema_version: 1, mode: 'custom', targets }
    : { ...BALANCED_TASTE_GOAL, targets: {} };
}

function tasteGoalSummary(goal) {
  const normalized = normalizeTasteGoal(goal);
  if (normalized.mode === 'balanced') {
    return 'Balanced';
  }
  return Object.entries(normalized.targets)
    .map(([attribute, level]) => `${TASTE_TAG_LABELS[attribute] || attribute} ${level}`)
    .join(', ');
}

function setTasteGoalTarget(goal, attribute, level) {
  const targets = { ...(goal?.targets || {}) };
  if (level === 'unspecified') {
    delete targets[attribute];
  } else {
    targets[attribute] = level;
  }
  return { schema_version: 1, mode: 'custom', targets };
}

function Panel({ title, subtitle, action, children }) {
  return (
    <section className='border-base-300 bg-base-100 rounded-md border p-4'>
      {(title || subtitle || action) && (
        <div className='mb-4 flex items-start justify-between gap-3'>
          <div className='min-w-0'>
            {title && <h2 className='text-base font-semibold sm:text-lg'>{title}</h2>}
            {subtitle && <p className='text-base-content/60 mt-0.5 text-xs'>{subtitle}</p>}
          </div>
          {action}
        </div>
      )}
      {children}
    </section>
  );
}

function Modal({ title, onClose, children }) {
  return (
    <div className='fixed inset-0 z-50 flex items-center justify-center bg-black/60 p-4'>
      <div
        className='bg-base-100 border-base-300 max-h-[calc(100vh_-_2rem)] w-full max-w-lg overflow-y-auto rounded-md border p-4 shadow-xl'
        role='dialog'
        aria-modal='true'
      >
        <div className='mb-4 flex items-center justify-between gap-3'>
          <h2 className='text-lg font-semibold'>{title}</h2>
          <button type='button' className='btn btn-ghost btn-sm' onClick={onClose}>
            Close
          </button>
        </div>
        {children}
      </div>
    </div>
  );
}

function Drawer({ title, subtitle, onClose, children }) {
  return (
    <div className='fixed inset-0 z-50 flex justify-end bg-black/55'>
      <button
        type='button'
        className='absolute inset-0 cursor-default'
        aria-label='Close drawer'
        onClick={onClose}
      />
      <aside
        className='bg-base-100 border-base-300 relative flex h-full w-full flex-col border-l shadow-xl sm:max-w-lg'
        role='dialog'
        aria-modal='true'
      >
        <div className='border-base-300 flex shrink-0 items-start justify-between gap-3 border-b p-4'>
          <div className='min-w-0'>
            <h2 className='text-lg font-semibold'>{title}</h2>
            {subtitle && <div className='text-base-content/60 mt-1 text-sm'>{subtitle}</div>}
          </div>
          <button type='button' className='btn btn-ghost btn-sm shrink-0' onClick={onClose}>
            Close
          </button>
        </div>
        <div className='min-h-0 flex-1 overflow-y-auto p-4'>{children}</div>
      </aside>
    </div>
  );
}

function StatCard({ label, value, sublabel = '', tone = 'neutral' }) {
  const tones = {
    neutral: 'border-base-300 bg-base-200/40',
    primary: 'border-primary/40 bg-primary/10',
    success: 'border-success/40 bg-success/10',
    warning: 'border-warning/40 bg-warning/10',
    error: 'border-error/40 bg-error/10',
  };
  return (
    <div className={`min-w-0 rounded-md border p-3 ${tones[tone] || tones.neutral}`}>
      <div className='text-base-content/60 text-xs tracking-wide uppercase'>{label}</div>
      <div className='mt-1 min-h-6 text-base leading-tight font-semibold break-words tabular-nums'>
        {value || 'None'}
      </div>
      {sublabel && <div className='text-base-content/60 mt-0.5 text-xs tabular-nums'>{sublabel}</div>}
    </div>
  );
}

function InfoRow({ label, value }) {
  return (
    <div className='border-base-300/70 flex min-w-0 flex-col gap-1 border-b py-2 last:border-b-0 sm:flex-row sm:items-center sm:justify-between'>
      <span className='text-base-content/60 shrink-0 text-xs tracking-wide uppercase'>{label}</span>
      <span className='min-w-0 text-sm font-medium break-words'>{value || 'None'}</span>
    </div>
  );
}

function StatusPill({ tone = 'neutral', children }) {
  const tones = {
    neutral: 'badge-neutral',
    primary: 'badge-primary',
    success: 'badge-success',
    warning: 'badge-warning',
    error: 'badge-error',
  };
  return (
    <span className={`badge badge-sm whitespace-nowrap ${tones[tone] || tones.neutral}`}>
      {children}
    </span>
  );
}

function IconButton({ icon, label, onClick, tone = 'outline', size = 'sm', disabled = false }) {
  const sizeClass = size === 'md' ? 'h-10 w-10 min-h-10' : 'btn-sm';
  return (
    <button
      type='button'
      className={`btn btn-square shrink-0 ${sizeClass} ${tone === 'primary' ? 'btn-primary' : 'btn-outline'}`}
      disabled={disabled}
      onClick={onClick}
      aria-label={label}
      title={label}
    >
      <FontAwesomeIcon icon={icon} />
    </button>
  );
}

function optionalNumber(value) {
  if (value === '' || value === null || value === undefined) {
    return undefined;
  }
  const parsed = Number(value);
  return Number.isFinite(parsed) ? parsed : undefined;
}

function optionalText(value) {
  if (typeof value !== 'string') {
    return undefined;
  }
  const normalized = value.trim();
  return normalized && normalized.toLowerCase() !== 'null' ? normalized : undefined;
}

function formatNumber(value, digits = 1, suffix = '') {
  const number = optionalNumber(value);
  return number === undefined ? '-' : `${number.toFixed(digits)}${suffix}`;
}

function signedNumber(value) {
  const number = optionalNumber(value);
  return number === undefined ? '-' : `${number >= 0 ? '+' : ''}${number.toFixed(1)}`;
}

function recipeDomainForm(value = DEFAULT_RECIPE_DOMAIN) {
  return Object.fromEntries(
    Object.entries(DEFAULT_RECIPE_DOMAIN).map(([key, fallback]) => [
      key,
      String(optionalNumber(value?.[key]) ?? fallback),
    ]),
  );
}

function recipeDomainPayload(form) {
  return {
    grind_radius_steps: Number(form.grindRadiusSteps),
    dose_min_g: Number(form.doseMinG),
    dose_max_g: Number(form.doseMaxG),
    target_output_min_g: Number(form.targetOutputMinG),
    target_output_max_g: Number(form.targetOutputMaxG),
  };
}

function validRecipeDomainForm(form, currentDose) {
  const domain = recipeDomainPayload(form);
  const dose = optionalNumber(currentDose);
  return (
    Object.entries(domain).every(([key, value]) => {
      const [minimum, maximum] = RECIPE_DOMAIN_ENVELOPE[key];
      return Number.isFinite(value) && value >= minimum && value <= maximum;
    }) &&
    domain.dose_max_g > domain.dose_min_g &&
    domain.target_output_max_g > domain.target_output_min_g &&
    (dose === undefined || (dose >= domain.dose_min_g && dose <= domain.dose_max_g))
  );
}

function providerLabel(value) {
  return PROVIDER_LABELS[value] || 'Disabled';
}

function contextLabel(context, fallback = 'None') {
  if (!context) {
    return fallback;
  }
  const name = context.name || fallback;
  return Number(context.bag_index) > 0 ? `${name} - Bag ${context.bag_index}` : name;
}

function contextDropdownLabel(context) {
  const label = contextLabel(context);
  return context.status === 'retired' ? `${label} (retired)` : label;
}

function sortedContexts(contexts, activeId) {
  const rank = context => (context.id === activeId ? 0 : context.status === 'retired' ? 2 : 1);
  return [...contexts].sort((left, right) => rank(left) - rank(right));
}

function selectableContexts(contexts, activeId) {
  return contexts.filter(context => context.id === activeId || context.status !== 'retired');
}

function grinderAdjustmentMode(value) {
  return value === 'stepless' ? 'stepless' : 'stepped';
}

function emptyGrinderForm(context = null) {
  return {
    name: context?.name || '',
    currentAbsoluteStep:
      context?.current_absolute_step === undefined ? '' : String(context.current_absolute_step),
    micronsPerStep: context?.microns_per_step === undefined ? '' : String(context.microns_per_step),
    stepDirection: context?.step_direction || 'higher_is_finer',
    adjustmentMode: grinderAdjustmentMode(context?.grinder_adjustment_mode),
  };
}

function grinderPayload(form, { includeName = false, create = false } = {}) {
  const payload = {
    step_direction: form.stepDirection || 'higher_is_finer',
    grinder_adjustment_mode: grinderAdjustmentMode(form.adjustmentMode),
    reference_label: 'Initial setting',
  };
  if (includeName) {
    payload.name = form.name.trim();
  }
  const micronsPerStep = optionalNumber(form.micronsPerStep);
  if (micronsPerStep !== undefined) {
    payload.microns_per_step = micronsPerStep;
  } else if (!create) {
    payload.microns_per_step = null;
  }
  const currentAbsoluteStep = optionalNumber(form.currentAbsoluteStep);
  if (currentAbsoluteStep !== undefined) {
    payload.current_absolute_step = currentAbsoluteStep;
    if (create) {
      payload.absolute_reference_step = currentAbsoluteStep;
      payload.current_relative_step = 0;
    }
  }
  return payload;
}

function grinderPositionText(context) {
  const absolute = optionalNumber(context?.current_absolute_step);
  if (absolute !== undefined) {
    return `Setting ${absolute.toFixed(1)}`;
  }
  const relative = optionalNumber(context?.current_relative_step);
  return relative === undefined ? 'Not recorded' : `${signedNumber(relative)} steps from reference`;
}

function currentRecommendation(settings, activeGrinder) {
  const recommendationId = optionalText(settings?.rlLastRecommendationId);
  if (!recommendationId) {
    const saved = settings?.rlSavedRecommendation;
    if (!saved?.recommendation_id) return null;
    return {
      id: saved.recommendation_id,
      status: saved.status,
      saved: true,
      createdAt: saved.created_at,
      projectedRelativeStepFromReference: optionalNumber(
        saved.projected_relative_step_from_reference,
      ),
      projectedAbsoluteStep: optionalNumber(saved.projected_absolute_step),
      nextDoseG: optionalNumber(saved.next_dose_g),
      targetYieldG: optionalNumber(saved.target_yield_g),
      targetRatio: optionalNumber(saved.target_ratio),
    };
  }
  const grindDeltaStepsFromCurrent = optionalNumber(
    settings.rlRecommendationGrindDeltaStepsFromCurrent,
  );
  const reportedCurrentAbsolute = settings.rlRecommendationHasCurrentAbsoluteStep
    ? optionalNumber(settings.rlRecommendationCurrentAbsoluteStep)
    : undefined;
  const reportedProjectedAbsolute = settings.rlRecommendationHasProjectedAbsoluteStep
    ? optionalNumber(settings.rlRecommendationProjectedAbsoluteStep)
    : undefined;
  const currentAbsolute =
    reportedCurrentAbsolute ?? optionalNumber(activeGrinder?.current_absolute_step);
  const projectedRelative = optionalNumber(
    settings.rlRecommendationProjectedRelativeStepFromReference,
  );
  const absoluteReference = optionalNumber(activeGrinder?.absolute_reference_step);
  const projectedAbsolute =
    reportedProjectedAbsolute ??
    (projectedRelative !== undefined && absoluteReference !== undefined
      ? absoluteReference + projectedRelative
      : currentAbsolute !== undefined && grindDeltaStepsFromCurrent !== undefined
        ? currentAbsolute + grindDeltaStepsFromCurrent
        : undefined);
  return {
    id: recommendationId,
    status:
      settings.rlRecommendationMode === 'restore_best' &&
      settings.rlRestoreBestStatus === 'restored'
        ? 'restored'
        : settings.rlRecommendationStatus || settings.rlRecommendationApplyStatus || '',
    grindDeltaStepsFromCurrent,
    projectedRelativeStepFromReference: projectedRelative,
    currentAbsoluteStep: currentAbsolute,
    projectedAbsoluteStep: projectedAbsolute,
    nextDoseG: optionalNumber(settings.rlRecommendationNextDoseG),
    targetYieldG: optionalNumber(settings.rlRecommendationTargetYieldG),
    targetRatio: optionalNumber(settings.rlRecommendationTargetRatio),
  };
}

function unifiedLiveModeLabel(liveAssistPumpMode, unifiedFlowMode) {
  if (liveAssistPumpMode === 'flow_only') return 'Flow only';
  if (liveAssistPumpMode === 'pressure_only') return 'Pressure only';
  return unifiedFlowMode ? 'Flow' : 'Adaptive';
}

function unifiedRegimeLabel(regime) {
  const labels = {
    shot1_baseline: 'Baseline shot',
    initial_contrast_probe: 'Initial style contrast probe',
    early_eubo: 'Exploring live style',
    post_unlock_eubo: 'Exploring unlocked pressure corridor',
    trust_region_refine: 'Refining around best style',
    incumbent_lock_in: 'Holding winning live style',
    hw_corridor_unlock: 'Unlocking pressure corridor',
    hw_switching_cost_move: 'Adjusting grind / dose',
    profile_locked_hw_dial_in: 'Dialing grind / dose',
    profile_locked_hold: 'Recipe converged — holding grind / dose',
  };
  return labels[regime] || '';
}

function optimizerFallbackDescription(reason) {
  if (reason === 'cpbo_timeout') {
    return 'The last optimizer step timed out before finishing. Refresh status or pull another shot to retry.';
  }
  if (reason === 'cpbo_fit_failed') {
    return 'The last optimizer step could not compute a valid proposal. Check recipe limits or pull another valid shot.';
  }
  if (reason === 'aborted_for_brew') {
    return 'The last optimizer step was interrupted when a brew or update started.';
  }
  return '';
}

function recommendationStatus(
  recommendation,
  { isFullAdaptive = false, hasUnifiedIntent = false, unifiedLastRegime = '', fallbackReason = '' } = {},
) {
  if (!recommendation) {
    if (isFullAdaptive && hasUnifiedIntent) {
      return 'Live style ready';
    }
    if (!isFullAdaptive && unifiedLastRegime === 'profile_locked_hold') {
      return 'Hold recipe';
    }
    if (fallbackReason === 'cpbo_timeout' || fallbackReason === 'cpbo_fit_failed') {
      return 'Step incomplete';
    }
    return 'Waiting for a valid shot';
  }
  if (recommendation.saved) {
    const date = optionalNumber(recommendation.createdAt);
    return date > 0 ? `Saved ? ${new Date(date * 1000).toLocaleString()}` : 'Saved on device';
  }
  const labels = {
    restored: 'Restored',
    accepted: 'Accepted',
    edited: 'Edited',
    used: 'Accepted',
    ignored: 'Ignored',
    expired: 'Expired',
    superseded: 'Superseded',
  };
  return labels[recommendation.status] || 'Ready';
}

function recommendationGrind(recommendation) {
  if (!recommendation) {
    return '-';
  }
  if (recommendation.saved) {
    return recommendation.projectedAbsoluteStep !== undefined
      ? formatNumber(recommendation.projectedAbsoluteStep, 1)
      : recommendation.projectedRelativeStepFromReference !== undefined
        ? `${signedNumber(recommendation.projectedRelativeStepFromReference)} from reference`
        : '-';
  }
  return formatGrinderSettingTransition({
    currentAbsoluteStep: recommendation.currentAbsoluteStep,
    projectedAbsoluteStep: recommendation.projectedAbsoluteStep,
    projectedRelativeStep: recommendation.projectedRelativeStepFromReference,
    deltaSteps: recommendation.grindDeltaStepsFromCurrent,
  });
}

function runtimeHealth(settings) {
  const rejectedDeliveries = Number(settings?.rlLocalDeliveryRejectedCount || 0);
  const retryingDeliveries = Number(settings?.rlLocalDeliveryRetryCount || 0);
  const pendingDeliveries = Number(settings?.rlLocalDeliveryPendingCount || 0);
  if (rejectedDeliveries > 0) {
    return {
      tone: 'warning',
      summary: `${rejectedDeliveries} shot${rejectedDeliveries === 1 ? '' : 's'} rejected by local EspressoRL.`,
    };
  }
  if (retryingDeliveries > 0) {
    return {
      tone: 'warning',
      summary: `Retrying ${retryingDeliveries} shot deliver${retryingDeliveries === 1 ? 'y' : 'ies'}.`,
    };
  }
  if (pendingDeliveries > 0) {
    return {
      tone: 'neutral',
      summary: `Waiting for EspressoRL to accept ${pendingDeliveries} shot${pendingDeliveries === 1 ? '' : 's'}.`,
    };
  }
  const providerMode = settings?.rlProviderMode || 'disabled';
  if (providerMode === 'on_board') {
    if (settings?.rlProviderStatus === 'ready') {
      const liveAssistOn = settings?.rlOnBoardShadowOnly === false;
      const shadowLogOn = settings?.rlOnBoardShadowLogging !== false;
      return {
        tone: liveAssistOn ? 'warning' : 'success',
        summary:
          settings?.rlRuntimeHealthSummary ||
          (liveAssistOn
            ? 'On-board ESP32-S3 Live Assist active.'
            : shadowLogOn
              ? 'On-board ESP32-S3 ready (Live Assist off, shadow logging on).'
              : 'On-board ESP32-S3 ready (Live Assist off).'),
      };
    }
    return { tone: 'warning', summary: 'On-board optimization is not enabled in this firmware build.' };
  }
  if (providerMode === 'off_board' && !settings?.rlMqttConfigured) {
    return { tone: 'warning', summary: 'Configure the MQTT broker to reach EspressoRL.' };
  }
  if (!settings?.rlStatusSeen) {
    return { tone: 'neutral', summary: 'Waiting for EspressoRL status.' };
  }
  if (!settings?.rlAddonOnline) {
    return { tone: 'warning', summary: 'EspressoRL is offline.' };
  }
  const status = settings?.rlRuntimeHealthStatus;
  return {
    tone:
      status === 'ready' || status === 'healthy'
        ? 'success'
        : status === 'error'
          ? 'error'
          : 'warning',
    summary: settings?.rlRuntimeHealthSummary || 'EspressoRL is connected.',
  };
}

function RuntimeDetails({ settings }) {
  const health = runtimeHealth(settings);
  const warnings = Array.isArray(settings?.rlRuntimeHealthWarnings)
    ? settings.rlRuntimeHealthWarnings
    : [];
  const waiting = Array.isArray(settings?.rlRuntimeHealthWaitingReasons)
    ? settings.rlRuntimeHealthWaitingReasons
    : [];
  const localPending = Number(settings?.rlLocalDeliveryPendingCount || 0);
  const localRetry = Number(settings?.rlLocalDeliveryRetryCount || 0);
  const localRejected = Number(settings?.rlLocalDeliveryRejectedCount || 0);
  const localDeliveryAttention = localPending + localRetry + localRejected > 0;
  const localDeliveryError = optionalText(settings?.rlLocalDeliveryLastError);
  const fallbackReason = optionalText(settings?.rlOptimizerFallbackReason);
  const fallbackNote = optimizerFallbackDescription(fallbackReason);
  return (
    <details className='border-base-300 mt-4 rounded-md border'>
      <summary className='flex cursor-pointer list-none items-center justify-between gap-3 p-3'>
        <span className='min-w-0 text-sm font-medium'>{health.summary}</span>
        <StatusPill tone={fallbackNote ? 'warning' : health.tone}>
          {localDeliveryAttention
            ? 'Delivery'
            : fallbackNote
              ? 'Attention'
              : settings?.rlRuntimeHealthStatus || 'Status'}
        </StatusPill>
      </summary>
      <div className='border-base-300 space-y-2 border-t p-3'>
        <InfoRow label='Storage' value={settings?.rlRuntimeHealthStorageBackend || 'Unknown'} />
        {fallbackNote && <div className='text-warning text-sm'>{fallbackNote}</div>}
        {localDeliveryAttention && (
          <InfoRow
            label='Local delivery'
            value={`${localPending} pending / ${localRetry} retry / ${localRejected} rejected`}
          />
        )}
        {localDeliveryAttention && localDeliveryError && (
          <div className='text-warning text-sm'>Local delivery: {localDeliveryError}</div>
        )}
        {[...warnings, ...waiting].slice(0, 6).map(message => (
          <div key={message} className='text-base-content/70 text-sm'>
            {message}
          </div>
        ))}
      </div>
    </details>
  );
}

function GrinderFields({ form, setField }) {
  return (
    <div className='space-y-4'>
      <label className='form-control'>
        <span className='label-text mb-1 text-sm'>Grinder name</span>
        <input
          type='text'
          className='input input-bordered w-full'
          value={form.name}
          onInput={event => setField('name', event.currentTarget.value)}
          autocomplete='off'
          placeholder='Enter grinder name'
        />
      </label>
      <div className='grid grid-cols-1 gap-3 sm:grid-cols-2'>
        <label className='form-control'>
          <span className='label-text mb-1 text-sm'>Current setting</span>
          <input
            type='number'
            step={form.adjustmentMode === 'stepless' ? '0.1' : '1'}
            className='input input-bordered w-full'
            value={form.currentAbsoluteStep}
            onInput={event => setField('currentAbsoluteStep', event.currentTarget.value)}
            placeholder='Optional'
          />
        </label>
        <label className='form-control'>
          <span className='label-text mb-1 text-sm'>Microns per marker</span>
          <input
            type='number'
            min='0.1'
            step='0.1'
            className='input input-bordered w-full'
            value={form.micronsPerStep}
            onInput={event => setField('micronsPerStep', event.currentTarget.value)}
            placeholder='Optional — leave blank to auto-calibrate'
          />
        </label>
        <label className='form-control'>
          <span className='label-text mb-1 text-sm'>Scale direction</span>
          <select
            className='select select-bordered w-full'
            value={form.stepDirection}
            onChange={event => setField('stepDirection', event.currentTarget.value)}
          >
            <option value='higher_is_finer'>Higher is finer</option>
            <option value='higher_is_coarser'>Higher is coarser</option>
          </select>
        </label>
        <label className='form-control'>
          <span className='label-text mb-1 text-sm'>Adjustment</span>
          <select
            className='select select-bordered w-full'
            value={form.adjustmentMode}
            onChange={event => setField('adjustmentMode', event.currentTarget.value)}
          >
            <option value='stepped'>Stepped</option>
            <option value='stepless'>Stepless</option>
          </select>
        </label>
      </div>
    </div>
  );
}

export function AutoTuning() {
  const apiService = useContext(ApiServiceContext);
  const isConnected = connected.value;
  const snapshotRef = useRef(null);
  const [settings, setSettings] = useState(null);
  const [loading, setLoading] = useState(true);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState('');
  const [dialog, setDialog] = useState(null);
  const [drawer, setDrawer] = useState(null);
  const [beanName, setBeanName] = useState('');
  const [beanEditName, setBeanEditName] = useState('');
  const [grinderForm, setGrinderForm] = useState(emptyGrinderForm());
  const [tasteGoalDraft, setTasteGoalDraft] = useState({ ...BALANCED_TASTE_GOAL, targets: {} });
  const [recipeDomainDraft, setRecipeDomainDraft] = useState(recipeDomainForm());
  const [cpboComparisonDraft, setCpboComparisonDraft] = useState('best_incumbent');
  const [doseTargetDraft, setDoseTargetDraft] = useState('18');
  const [onBoardLive, setOnBoardLive] = useState(null);
  const [rlModels, setRlModels] = useState(null);
  const [rlModelBusy, setRlModelBusy] = useState(false);
  const [rlModelNotice, setRlModelNotice] = useState(null);

  const loadRlModels = useCallback(async () => {
    try {
      const response = await fetch('/api/rl/models');
      if (!response.ok) return;
      const data = await response.json();
      setRlModels(data);
    } catch {
      // Ignore transient fetch errors while offline or during reconnect.
    }
  }, []);

  const uploadRlModelFile = useCallback(
    async (kind, file) => {
      if (!file) return;
      setRlModelBusy(true);
      setRlModelNotice(null);
      try {
        const response = await fetch(`/api/rl/models?kind=${encodeURIComponent(kind)}`, {
          method: 'POST',
          headers: { 'Content-Type': 'application/octet-stream' },
          body: await file.arrayBuffer(),
        });
        const data = await response.json().catch(() => ({}));
        if (!response.ok || data.ok === false) {
          throw new Error(data.error || `Upload failed (HTTP ${response.status}).`);
        }
        setRlModelNotice({
          tone: 'success',
          text: `Verified ${kind === 'actor' ? 'actor.bin' : 'h3.bin'} (${(Number(data.bytes || file.size) / 1024).toFixed(1)} KB); saving to LittleFS and reloading…`,
        });
        setTimeout(() => {
          loadRlModels();
          if (isConnected) apiService?.request({ tp: 'req:rl:status:refresh' }).catch(() => {});
        }, 1200);
      } catch (caught) {
        setRlModelNotice({ tone: 'error', text: caught.message || 'Model upload failed.' });
      } finally {
        setRlModelBusy(false);
      }
    },
    [apiService, isConnected, loadRlModels],
  );

  const revertRlModelOverrides = useCallback(async () => {
    setRlModelBusy(true);
    setRlModelNotice(null);
    try {
      const response = await fetch('/api/rl/models?kind=all', { method: 'DELETE' });
      const data = await response.json().catch(() => ({}));
      if (!response.ok || data.ok === false) {
        throw new Error(data.error || 'Unable to revert model overrides.');
      }
      setRlModelNotice({
        tone: 'success',
        text: 'Cleared LittleFS overrides; reverting to bundled release models…',
      });
      setTimeout(() => {
        loadRlModels();
        if (isConnected) apiService?.request({ tp: 'req:rl:status:refresh' }).catch(() => {});
      }, 800);
    } catch (caught) {
      setRlModelNotice({ tone: 'error', text: caught.message || 'Revert failed.' });
    } finally {
      setRlModelBusy(false);
    }
  }, [apiService, isConnected, loadRlModels]);

  const mergeLiveSettings = useCallback(update => {
    if (snapshotRef.current) Object.assign(snapshotRef.current.patch, update);
    setSettings(current => ({ ...(current || {}), ...update }));
  }, []);

  const loadSettings = useCallback(async () => {
    snapshotRef.current?.controller.abort();
    const snapshot = { patch: {}, controller: new AbortController() };
    snapshotRef.current = snapshot;
    try {
      const response = await fetch('/api/settings', { signal: snapshot.controller.signal });
      if (!response.ok) throw new Error('Unable to load Auto Tuning settings.');
      const loaded = await response.json();
      if (snapshotRef.current !== snapshot) return;
      const merged = { ...loaded, ...snapshot.patch };
      setSettings(merged);
      setDoseTargetDraft(String(optionalNumber(merged.rlDoseTargetG) ?? 18));
      setLoading(false);
    } catch (caught) {
      if (caught.name !== 'AbortError') throw caught;
    } finally {
      if (snapshotRef.current === snapshot) snapshotRef.current = null;
    }
  }, []);

  useLayoutEffect(() => {
    loadSettings().catch(caught => {
      setError(caught.message);
      setLoading(false);
    });
    if (isConnected) apiService?.request({ tp: 'req:rl:status:refresh' }).catch(() => {});
    return () => {
      snapshotRef.current?.controller.abort();
      snapshotRef.current = null;
    };
  }, [apiService, isConnected, loadSettings]);

  useLayoutEffect(() => {
    if (!apiService) return undefined;
    const statusListener = apiService.on('evt:rl:status', message => {
      mergeLiveSettings(message);
      if (optionalNumber(message.rlDoseTargetG) !== undefined) {
        setDoseTargetDraft(String(message.rlDoseTargetG));
      }
    });
    const recipeListener = apiService.on('evt:rl:recipe', message => {
      mergeLiveSettings(message);
      if (optionalNumber(message.rlDoseTargetG) !== undefined)
        setDoseTargetDraft(String(message.rlDoseTargetG));
    });
    const recommendationListener = apiService.on('evt:rl:recommendation', message => {
      mergeLiveSettings({
        rlLastRecommendationId: message.recommendation_id,
        rlSavedRecommendation: message,
        rlRecommendationStatus: message.status,
        rlRecommendationMode: message.mode,
        rlRecommendationGrindDeltaStepsFromCurrent: message.grind_delta_steps_from_current,
        rlRecommendationProjectedRelativeStepFromReference:
          message.projected_relative_step_from_reference,
        rlRecommendationHasCurrentAbsoluteStep: message.has_current_absolute_step,
        rlRecommendationCurrentAbsoluteStep: message.current_absolute_step,
        rlRecommendationHasProjectedAbsoluteStep: message.has_projected_absolute_step,
        rlRecommendationProjectedAbsoluteStep: message.projected_absolute_step,
        rlRecommendationNextDoseG: message.next_dose_g,
        rlRecommendationTargetYieldG: message.target_yield_g,
        rlRecommendationTargetRatio: message.target_ratio,
      });
    });
    const recommendationClearListener = apiService.on('evt:rl:recommendation-clear', () => {
      mergeLiveSettings({
        rlLastRecommendationId: '',
        rlRecommendationStatus: '',
        rlRecommendationApplyStatus: '',
      });
    });
    const onBoardLiveListener = apiService.on('evt:rl:onboard-live', message => {
      setOnBoardLive(message);
    });
    return () => {
      apiService.off('evt:rl:status', statusListener);
      apiService.off('evt:rl:recipe', recipeListener);
      apiService.off('evt:rl:recommendation', recommendationListener);
      apiService.off('evt:rl:recommendation-clear', recommendationClearListener);
      apiService.off('evt:rl:onboard-live', onBoardLiveListener);
    };
  }, [apiService, mergeLiveSettings]);

  const run = useCallback(
    async (tp, payload = {}) => {
      if (!apiService) {
        return false;
      }
      setBusy(true);
      setError('');
      try {
        const response = await apiService.request({ tp, ...payload });
        if (response?.error) {
          throw new Error(response.error);
        }
        await loadSettings();
        return true;
      } catch (caught) {
        setError(caught?.message || 'Auto Tuning request failed.');
        return false;
      } finally {
        setBusy(false);
      }
    },
    [apiService, loadSettings],
  );

  const setGrinderField = useCallback((field, value) => {
    setGrinderForm(current => ({ ...current, [field]: value }));
  }, []);

  useEffect(() => {
    if (drawer === 'advanced' && settings?.rlProviderMode === 'on_board') {
      loadRlModels();
    }
  }, [drawer, settings?.rlProviderMode, loadRlModels]);

  if (loading) {
    return (
      <div className='flex w-full items-center justify-center py-16'>
        <Spinner size={8} />
      </div>
    );
  }
  if (!settings?.rlAutoTuningEnabled) {
    return (
      <div className='mx-auto w-full max-w-4xl space-y-4'>
        <h1 className='text-2xl font-bold sm:text-3xl'>Auto Tuning</h1>
        <Panel>Enable Auto Tuning in Settings to use this page.</Panel>
      </div>
    );
  }

  const beanContexts = Array.isArray(settings.rlBeanContexts) ? settings.rlBeanContexts : [];
  const grinderContexts = Array.isArray(settings.rlGrinderContexts)
    ? settings.rlGrinderContexts
    : [];
  const activeBean = beanContexts.find(context => context.id === settings.rlBeanContextId) || null;
  const selectedGrinder = grinderContexts.find(
    context => context.id === settings.rlGrinderContextId,
  );
  const activeGrinder = selectedGrinder ? { ...selectedGrinder, ...settings.rlCurrentGrind } : null;
  const activeTasteGoal = normalizeTasteGoal(settings.rlTasteGoal);
  const activeTasteGoalSummary = tasteGoalSummary(activeTasteGoal);
  const recommendation = currentRecommendation(settings, activeGrinder);
  const recommendationPromptable =
    !!recommendation &&
    !recommendation.saved &&
    settings.rlRecommendationMode !== 'restore_best' &&
    PROMPTABLE_RECOMMENDATION_STATUSES.has(recommendation.status || '');
  const dialInOn = !!settings.rlLocalOptimizationEnabled && !settings.rlOptimizationPaused;
  const isOnBoardReady =
    settings.rlProviderMode === 'on_board' && settings.rlProviderStatus === 'ready';
  const isOffBoardLiveAssistReady =
    settings.rlProviderMode === 'off_board' &&
    !!settings.rlAddonOnline &&
    !!settings.rlOffBoardLiveAssistReady;
  const isLiveAssistCapable = isOnBoardReady || isOffBoardLiveAssistReady;
  const liveAssistOn = isLiveAssistCapable && settings.rlOnBoardShadowOnly === false;
  const tasteLearningOn = isLiveAssistCapable && settings.rlOnBoardTasteLearning === true;
  const actorHistoryPairs = Math.max(0, Number(settings.rlOnBoardActorHistoryPairs || 0));
  const shadowLoggingOn = settings.rlOnBoardShadowLogging !== false;
  const liveAssistPumpMode =
    settings.rlLiveAssistPumpMode === 'pressure_only' ||
    settings.rlLiveAssistPumpMode === 'flow_only'
      ? settings.rlLiveAssistPumpMode
      : 'adaptive';
  const unifiedControlMode =
    settings.rlUnifiedControlMode === 'full_adaptive' ? 'full_adaptive' : 'profile_locked';
  const isFullAdaptive = unifiedControlMode === 'full_adaptive';
  const hasUnifiedIntent = isFullAdaptive && !!settings.rlUnifiedHasActiveIntent;
  const unifiedLiveModeText = unifiedLiveModeLabel(
    liveAssistPumpMode,
    !!settings.rlUnifiedIntentFlowMode,
  );
  const unifiedRegimeText = unifiedRegimeLabel(settings.rlUnifiedLastRegime || '');
  const recommendationStatusText = recommendationStatus(recommendation, {
    isFullAdaptive,
    hasUnifiedIntent,
    unifiedLastRegime: settings.rlUnifiedLastRegime || '',
    fallbackReason: settings.rlOptimizerFallbackReason || '',
  });
  const fallbackNoticeText = optimizerFallbackDescription(settings.rlOptimizerFallbackReason || '');
  const activeProfileLabel =
    settings.rlOptimizerProfileLabel || settings.rlOptimizerProfileId || 'Waiting for profile';
  const currentGrindValue = grinderSettingValueText(activeGrinder) || '-';
  const recGrindCard = formatRecommendationGrindCard(recommendation, activeGrinder);
  const recDoseCard = recommendation?.saved
    ? { text: formatNumber(recommendation.nextDoseG, 1, ' g'), changed: false, sublabel: '' }
    : formatRecipeValueTransition(settings.rlDoseTargetG, recommendation?.nextDoseG, {
        digits: 1,
        suffix: ' g',
        eps: 0.05,
      });
  const recYieldCard = recommendation?.saved
    ? { text: formatNumber(recommendation.targetYieldG, 1, ' g'), changed: false, sublabel: '' }
    : formatRecipeValueTransition(settings.rlCurrentYieldG, recommendation?.targetYieldG, {
        digits: 1,
        suffix: ' g',
        eps: 0.25,
      });
  const estLiveYieldG =
    optionalNumber(settings.rlDoseTargetG) !== undefined &&
    optionalNumber(settings.rlUnifiedIntentRatio) !== undefined
      ? settings.rlDoseTargetG * settings.rlUnifiedIntentRatio
      : undefined;
  const recipeDomain = settings.rlRecipeDomain || DEFAULT_RECIPE_DOMAIN;
  const doseTarget = optionalNumber(doseTargetDraft);
  const doseTargetValid =
    doseTarget !== undefined &&
    doseTarget >= recipeDomain.doseMinG &&
    doseTarget <= recipeDomain.doseMaxG;

  const toggleDialIn = () => {
    if (busy || (!dialInOn && !activeBean)) return;
    run('req:rl:local-optimization', { enabled: !dialInOn });
  };

  const toggleLiveAssist = () => {
    if (busy || !isLiveAssistCapable) return;
    const enabling = !liveAssistOn;
    if (enabling && !window.confirm(LIVE_ASSIST_CONFIRM_MESSAGE)) {
      return;
    }
    run('req:rl:onboard:mode', { shadow_only: !enabling });
  };

  const toggleTasteLearning = () => {
    if (busy || !isLiveAssistCapable || (!tasteLearningOn && !activeBean)) return;
    run('req:rl:onboard:mode', { taste_learning: !tasteLearningOn });
  };

  const clearTasteHistory = () => {
    if (busy || !isLiveAssistCapable || actorHistoryPairs <= 0) return;
    if (
      !window.confirm(
        'Clear learned taste comparisons for this bean? Your saved recipe stays untouched.',
      )
    ) {
      return;
    }
    run('req:rl:onboard:mode', { clear_taste_history: true });
  };

  const openBeanDrawer = () => {
    setBeanEditName(activeBean?.name || '');
    setDrawer('bean');
  };
  const openGrinderDrawer = () => {
    setGrinderForm(emptyGrinderForm(activeGrinder));
    setDrawer('grinder');
  };
  const openTasteGoalDrawer = () => {
    setTasteGoalDraft(activeTasteGoal);
    setDrawer('taste-goal');
  };
  const openAdvancedDrawer = () => {
    setRecipeDomainDraft(recipeDomainForm(settings.rlRecipeDomain));
    setCpboComparisonDraft(cpboComparisonMode(settings.rlCPBOComparisonMode));
    setDrawer('advanced');
  };

  return (
    <div className='mx-auto flex w-full max-w-6xl flex-col gap-4'>
      <div className='flex flex-col gap-3 sm:flex-row sm:items-start sm:justify-between'>
        <div>
          <h1 className='text-2xl font-bold sm:text-3xl'>Auto Tuning</h1>
          <div className='mt-2 flex flex-wrap gap-2'>
            <StatusPill tone='primary'>{providerLabel(settings.rlProviderMode)}</StatusPill>
            <StatusPill
              tone={
                !isFullAdaptive && settings.rlCPBOLocallyConverged
                  ? 'primary'
                  : dialInOn
                    ? 'success'
                    : 'neutral'
              }
            >
              {!isFullAdaptive && settings.rlCPBOLocallyConverged
                ? 'Dial-In: Converged'
                : dialInOn
                  ? 'Dial-In: On'
                  : 'Dial-In: Off'}
            </StatusPill>
            {isLiveAssistCapable && (
              <StatusPill tone={isFullAdaptive ? 'primary' : 'neutral'}>
                {isFullAdaptive ? 'Scope: Full-Adaptive' : 'Scope: Profile-Locked'}
              </StatusPill>
            )}
            {isLiveAssistCapable && (
              <StatusPill tone={liveAssistOn ? 'warning' : 'neutral'}>
                {liveAssistOn
                  ? !dialInOn && tasteLearningOn && activeBean
                    ? 'Live Assist: Learning Taste'
                    : 'Live Assist: On'
                  : 'Live Assist: Off'}
              </StatusPill>
            )}
          </div>
        </div>
        <div className='flex flex-wrap gap-2'>
          <button
            type='button'
            className='btn btn-outline btn-sm'
            disabled={busy}
            onClick={openAdvancedDrawer}
          >
            <FontAwesomeIcon icon={faGear} />
            Advanced
          </button>
          <button
            type='button'
            className='btn btn-error btn-outline btn-sm'
            disabled={busy}
            onClick={() => {
              if (
                window.confirm(
                  'Reset local Auto Tuning shots, recommendations, queues, and contexts?',
                )
              ) {
                run('req:rl:local-reset');
              }
            }}
          >
            <FontAwesomeIcon icon={faTrashCan} />
            Reset local data
          </button>
        </div>
      </div>

      {error && <div className='alert alert-error text-sm'>{error}</div>}

      <div className={`grid grid-cols-1 gap-4 ${isLiveAssistCapable ? 'lg:grid-cols-2' : ''}`}>
        <Panel
          title='Dial-In'
          subtitle='Between-shot recipe & profile tuning (CPBO)'
          action={
            <label className='flex cursor-pointer items-center gap-2 text-sm font-medium'>
              <span>{dialInOn ? 'On' : 'Off'}</span>
              <input
                type='checkbox'
                className='toggle toggle-primary'
                checked={dialInOn}
                disabled={busy || (!dialInOn && !activeBean)}
                onChange={toggleDialIn}
                aria-label='Toggle Dial-In between-shot optimization'
              />
            </label>
          }
        >
          <div className='space-y-3'>
            {isLiveAssistCapable && (
              <div className='bg-base-200/60 space-y-2 rounded-md p-2.5'>
                <div className='flex items-center justify-between gap-2'>
                  <span className='text-xs font-medium tracking-wide uppercase opacity-75'>
                    Optimization scope
                  </span>
                  <span className='text-xs opacity-65'>
                    {isFullAdaptive ? 'No Stage 1/2 gate' : 'Equipped profile pinned'}
                  </span>
                </div>
                <div
                  className='join grid grid-cols-2'
                  role='group'
                  aria-label='Auto-Tuning optimization scope'
                >
                  {[
                    { key: 'profile_locked', label: 'Profile-Locked' },
                    { key: 'full_adaptive', label: 'Full-Adaptive' },
                  ].map(opt => (
                    <button
                      key={opt.key}
                      type='button'
                      className={`btn btn-xs join-item ${
                        unifiedControlMode === opt.key ? 'btn-primary' : 'btn-outline'
                      }`}
                      disabled={busy}
                      aria-pressed={unifiedControlMode === opt.key}
                      onClick={() => {
                        if (unifiedControlMode !== opt.key) {
                          run('req:rl:onboard:mode', { unified_control_mode: opt.key });
                        }
                      }}
                    >
                      {opt.label}
                    </button>
                  ))}
                </div>
              </div>
            )}
            <p className='text-sm opacity-80'>
              {dialInOn
                ? liveAssistOn
                  ? isFullAdaptive
                    ? 'Full-Adaptive Unified Stackelberg: jointly tunes grind/dose and live pressure, ratio & flow style (including Flow-Mode SOUP) with one axis per shot and no Stage 1/2 gate.'
                    : 'Profile-Locked Dial-In: tunes grind and dose (2D) for your equipped profile using hydraulic Kalman + follower value surface while Live Assist tracks live puck physics.'
                  : 'Active (Dial-In Only): asks post-shot taste comparisons and tunes grind and dose (2D) while keeping your profile target yield locked.'
                : liveAssistOn && activeBean && tasteLearningOn
                  ? isFullAdaptive
                    ? 'Full-Adaptive (grind locked): Live Assist explores and refines live pressure, ratio & flow style from post-shot comparisons with zero grind/dose prompts.'
                    : settings.rlCPBOLocallyConverged || settings.rlRestoreBestStatus === 'restored'
                      ? 'Stage 2 (Recipe Locked): Dial-In is done; Live Assist is learning your per-bean taste with no grind or dose prompts.'
                      : 'Off (manual grind & dose): Live Assist is learning your per-bean taste from lightweight post-shot comparisons.'
                  : activeBean
                    ? 'Off: grind and dose stay manual with no Dial-In prompts.'
                    : 'Select a bean below to enable Dial-In or per-bean taste learning.'}
            </p>
            <div className='flex flex-wrap items-center gap-2'>
              <button
                type='button'
                className='btn btn-outline btn-sm'
                disabled={
                  busy ||
                  !isConnected ||
                  !settings.rlCPBOBestShotId ||
                  settings.rlRestoreBestStatus === 'pending'
                }
                onClick={() => setDialog('stop-best')}
              >
                {settings.rlRestoreBestStatus === 'failed'
                  ? 'Retry restoring best recipe'
                  : 'Use best recipe'}
              </button>
              {!settings.rlCPBOBestShotId && (
                <span className='text-xs opacity-65'>
                  Available once a shot is recorded in this session.
                </span>
              )}
            </div>
            {settings.rlRestoreBestStatus && (
              <div role='status' aria-live='polite' className='text-xs opacity-80'>
                {settings.rlRestoreBestStatus === 'pending' &&
                  'Restoring best recipe. Keep the machine idle.'}
                {settings.rlRestoreBestStatus === 'restored' &&
                  'Best recipe restored and Dial-In turned off. Move your grinder manually to the setting shown below.'}
                {settings.rlRestoreBestStatus === 'failed' &&
                  'Could not restore best recipe. Check connection, profile, and limits, then retry.'}
              </div>
            )}
            {settings.rlRestoreBestStatus === 'restored' &&
              recommendation &&
              settings.rlRecommendationMode === 'restore_best' && (
                <p className='bg-base-200 rounded-md p-2.5 text-xs'>
                  <strong>Move grinder: {recommendationGrind(recommendation)}</strong> · Dose{' '}
                  {formatNumber(recommendation.nextDoseG, 1, 'g')} · Yield{' '}
                  {formatNumber(recommendation.targetYieldG, 1, 'g')}
                </p>
              )}
          </div>
        </Panel>

        {isLiveAssistCapable && (
          <Panel
            title='Live Assist'
            subtitle={
              isOnBoardReady
                ? 'Real-time 4 Hz closed-loop espresso policy (on-board)'
                : 'Real-time 4 Hz closed-loop espresso policy (off-board MQTT · 750 ms lease)'
            }
            action={
              <label className='flex cursor-pointer items-center gap-2 text-sm font-medium'>
                <span>{liveAssistOn ? 'On' : 'Off'}</span>
                <input
                  type='checkbox'
                  className='toggle toggle-warning'
                  checked={liveAssistOn}
                  disabled={busy}
                  onChange={toggleLiveAssist}
                  aria-label='Toggle Live Assist in-shot stabilization'
                />
              </label>
            }
          >
            <div className='space-y-3 text-sm'>
              <p className='opacity-80'>
                {liveAssistOn
                  ? dialInOn
                    ? isFullAdaptive
                      ? 'On (Full-Adaptive): executes the live 4 Hz policy toward the active target ratio, pressure cap & flow mode while Unified Stackelberg shifts grind only when needed.'
                      : 'On (Profile-Locked): runs the 4 Hz policy from live puck physics and your equipped profile while Dial-In tunes grind and dose.'
                    : tasteLearningOn && activeBean
                      ? isFullAdaptive
                        ? 'On (Full-Adaptive · Taste Learning): tunes live pressure, ratio & flow style directly from post-shot comparisons.'
                        : 'On (Learning Taste): runs the 4 Hz policy and personalizes extraction to your bean from post-shot comparisons.'
                      : 'On (No Learning): runs the 4 Hz policy from live puck physics with zero post-shot prompts.'
                  : shadowLoggingOn
                    ? 'Off: pump follows your profile untouched. Shadow logging is on in the background (configurable in Advanced).'
                    : 'Off: pump follows your profile untouched (4 Hz controller idle).'}
              </p>

              {hasUnifiedIntent && (
                <div className='bg-base-200/70 space-y-1 rounded-md px-3 py-2 text-xs'>
                  <div className='flex items-center justify-between gap-2'>
                    <span className='font-medium'>Next shot live style target</span>
                    <span className='badge badge-primary badge-xs'>{unifiedLiveModeText}</span>
                  </div>
                  <div className='opacity-80'>
                    Ratio {formatNumber(settings.rlUnifiedIntentRatio, 2)}x · Max pressure{' '}
                    {formatNumber(settings.rlUnifiedIntentMaxP, 1, 'bar')}
                    {settings.rlUnifiedLastAxis
                      ? ` · Last move: ${settings.rlUnifiedLastAxis === 'hardware_grind_dose' ? 'Grind / Dose' : 'Live Style'}`
                      : ''}
                  </div>
                </div>
              )}

              {liveAssistOn && dialInOn && !isFullAdaptive && (
                <div className='bg-base-200/70 rounded-md px-3 py-2 text-xs opacity-80'>
                  Per-bean taste learning unlocks automatically in Stage 2 once Dial-In converges or you lock the best recipe.
                </div>
              )}

              {liveAssistOn && !dialInOn && (
                <div className='border-base-300 space-y-2 border-t pt-3'>
                  <div className='flex items-center justify-between gap-3'>
                    <div className='min-w-0'>
                      <div className='text-sm font-medium'>Learn taste for this bean</div>
                      <p className='text-xs opacity-70'>
                        {!activeBean
                          ? 'Select a bean below to enable per-bean taste learning.'
                          : tasteLearningOn
                            ? actorHistoryPairs > 0
                              ? `Active · ${actorHistoryPairs} ${actorHistoryPairs === 1 ? 'comparison' : 'comparisons'} learned for ${activeBean.name}.`
                              : `Active · pulls lightweight post-shot comparisons once you pull Shot 2+.`
                            : 'Keep off while dialing grind & dose manually. Turn on once your recipe is set.'}
                      </p>
                    </div>
                    <input
                      type='checkbox'
                      className='toggle toggle-primary toggle-sm shrink-0'
                      checked={tasteLearningOn && !!activeBean}
                      disabled={busy || !activeBean}
                      onChange={toggleTasteLearning}
                      aria-label='Toggle per-bean Live Assist taste learning'
                    />
                  </div>
                  {actorHistoryPairs > 0 && (
                    <div className='flex justify-end'>
                      <button
                        type='button'
                        className='btn btn-ghost btn-xs text-xs opacity-75 hover:opacity-100'
                        disabled={busy}
                        onClick={clearTasteHistory}
                      >
                        Clear taste history ({actorHistoryPairs})
                      </button>
                    </div>
                  )}
                </div>
              )}
            </div>
          </Panel>
        )}
      </div>

      {dialog === 'stop-best' && (
        <Modal title='Use best recipe and turn Dial-In off?' onClose={() => setDialog(null)}>
          <div className='space-y-4'>
            {error && (
              <div role='alert' className='alert alert-error text-sm'>
                {error}
              </div>
            )}
            <p>
              Restore the best recorded recipe for {activeBean?.name || 'this bean'} (taste goal:{' '}
              {activeTasteGoalSummary}) and turn Dial-In off.
            </p>
            <p className='text-sm'>
              Any unanswered comparison will be discarded. Dose and yield (and any profile warp)
              will be restored within your limits; move your grinder manually. Live Assist stays as
              currently configured.
            </p>
            <div className='flex flex-col-reverse gap-2 sm:flex-row sm:justify-end'>
              <button
                type='button'
                className='btn min-h-12'
                disabled={busy}
                onClick={() => setDialog(null)}
              >
                Cancel
              </button>
              <button
                type='button'
                className='btn btn-primary h-auto min-h-12 py-3 whitespace-normal'
                disabled={busy || !isConnected}
                onClick={async () => {
                  if (await run('req:rl:optimization:stop-best')) setDialog(null);
                }}
              >
                Use best recipe
              </button>
            </div>
          </div>
        </Modal>
      )}

      <Panel title='Active Session' subtitle={`Profile: ${activeProfileLabel}`}>
        <div className='grid grid-cols-1 gap-4 md:grid-cols-2'>
          <div className='min-w-0'>
            <div className='text-base-content/60 mb-1.5 text-xs font-medium tracking-wide uppercase'>
              Bean
            </div>
            <div className='flex items-center gap-2'>
              <select
                className='select select-bordered h-10 min-h-10 min-w-0 flex-1'
                value={settings.rlBeanContextId || ''}
                disabled={busy}
                onChange={event => run('req:rl:context:switch', { id: event.currentTarget.value })}
              >
                <option value='' disabled>
                  Select bean
                </option>
                {selectableContexts(beanContexts, settings.rlBeanContextId).map(context => (
                  <option key={context.id} value={context.id}>
                    {contextDropdownLabel(context)}
                  </option>
                ))}
              </select>
              <IconButton
                icon={faGear}
                size='md'
                label='Manage bean contexts'
                onClick={openBeanDrawer}
                disabled={busy}
              />
              <IconButton
                icon={faPlus}
                size='md'
                label='Add bean context'
                tone='primary'
                disabled={busy}
                onClick={() => {
                  setBeanName('');
                  setDialog('bean-create');
                }}
              />
            </div>
          </div>

          <div className='min-w-0'>
            <div className='text-base-content/60 mb-1.5 flex items-center justify-between gap-2 text-xs font-medium tracking-wide uppercase'>
              <span>Grinder</span>
              <span className='normal-case opacity-80'>Position</span>
            </div>
            <div className='flex items-center gap-2'>
              <select
                className='select select-bordered h-10 min-h-10 min-w-0 flex-1'
                value={settings.rlGrinderContextId || ''}
                disabled={busy}
                onChange={event =>
                  run('req:rl:grinder-context:switch', { id: event.currentTarget.value })
                }
              >
                <option value='' disabled>
                  Select grinder
                </option>
                {selectableContexts(grinderContexts, settings.rlGrinderContextId).map(context => (
                  <option key={context.id} value={context.id}>
                    {contextDropdownLabel(context)}
                  </option>
                ))}
              </select>
              {activeGrinder && (
                <button
                  type='button'
                  className='border-base-300 bg-base-200/70 hover:bg-base-200 flex h-10 shrink-0 items-center rounded-md border px-3 text-sm font-medium whitespace-nowrap tabular-nums transition-colors'
                  disabled={busy}
                  onClick={openGrinderDrawer}
                  title='Edit grinder setting'
                >
                  {grinderCompactPositionText(activeGrinder)}
                </button>
              )}
              <IconButton
                icon={faGear}
                size='md'
                label='Manage grinder contexts'
                onClick={openGrinderDrawer}
                disabled={busy}
              />
              <IconButton
                icon={faPlus}
                size='md'
                label='Add grinder context'
                tone='primary'
                disabled={busy}
                onClick={() => {
                  setGrinderForm(emptyGrinderForm());
                  setDialog('grinder-create');
                }}
              />
            </div>
          </div>

          <div className='min-w-0'>
            <div className='text-base-content/60 mb-1.5 text-xs font-medium tracking-wide uppercase'>
              Taste goal
            </div>
            <button
              type='button'
              className='btn btn-outline border-base-content/20 hover:border-base-content/30 bg-base-100 h-10 min-h-10 w-full min-w-0 justify-between px-3 font-medium normal-case'
              disabled={busy || !activeBean || !activeGrinder}
              onClick={openTasteGoalDrawer}
            >
              <span className='min-w-0 truncate text-left'>{activeTasteGoalSummary}</span>
              <FontAwesomeIcon icon={faGear} className='shrink-0 opacity-70' />
            </button>
          </div>

          <div className='min-w-0'>
            <div className='text-base-content/60 mb-1.5 flex items-center justify-between gap-2 text-xs font-medium tracking-wide uppercase'>
              <span>Dose target</span>
              <span className='normal-case tabular-nums opacity-80'>
                {formatNumber(recipeDomain.doseMinG, 0)}–{formatNumber(recipeDomain.doseMaxG, 0)} g
              </span>
            </div>
            <div className='flex items-center gap-2'>
              <label className='input input-bordered flex h-10 min-h-10 min-w-0 flex-1 items-center gap-2'>
                <input
                  type='number'
                  min={recipeDomain.doseMinG}
                  max={recipeDomain.doseMaxG}
                  step='0.1'
                  className='min-w-0 flex-1 tabular-nums'
                  value={doseTargetDraft}
                  disabled={busy}
                  onInput={event => setDoseTargetDraft(event.currentTarget.value)}
                  aria-label='Dose target in grams'
                />
                <span className='text-base-content/60 text-sm'>g</span>
              </label>
              <IconButton
                icon={faSave}
                size='md'
                label='Save dose target'
                tone='primary'
                disabled={busy || !doseTargetValid}
                onClick={() => run('req:rl:dose-target:set', { dose_target_g: doseTarget })}
              />
            </div>
          </div>
        </div>

        <RuntimeDetails settings={settings} />

        <div className='border-base-300/70 mt-4 border-t pt-4' aria-label='Recommendation recipe'>
          <div className='mb-3 flex items-center justify-between gap-3'>
            <h3 className='text-sm font-semibold tracking-wide uppercase'>
              {recommendation?.saved
                ? 'Last recommendation'
                : settings.rlRecommendationMode === 'restore_best'
                  ? 'Best recorded recipe'
                  : 'Current Recommendation'}
            </h3>
            <span className='text-base-content/60 text-sm'>{recommendationStatusText}</span>
          </div>
          {recommendation ? (
            <div className='space-y-3'>
              <div className='grid grid-cols-1 gap-4 lg:grid-cols-[minmax(0,1fr)_auto]'>
                <div className='grid grid-cols-2 gap-3 xl:grid-cols-4'>
                  <StatCard
                    label='Grind'
                    value={recGrindCard.text}
                    sublabel={recGrindCard.sublabel}
                    tone={recGrindCard.changed ? 'primary' : 'neutral'}
                  />
                  <StatCard
                    label='Dose'
                    value={recDoseCard.text}
                    sublabel={recDoseCard.sublabel}
                    tone={recDoseCard.changed ? 'primary' : 'neutral'}
                  />
                  <StatCard
                    label='Yield'
                    value={recYieldCard.text}
                    sublabel={recYieldCard.sublabel}
                  />
                  <StatCard label='Ratio' value={`${formatNumber(recommendation.targetRatio, 2)}x`} />
                </div>
                <div className='flex min-w-0 flex-col justify-end gap-2 lg:w-48'>
                  <button
                    type='button'
                    className='btn btn-primary h-10 min-h-10 w-full'
                    disabled={busy || !recommendationPromptable}
                    onClick={() =>
                      run('req:rl:recommendation:use', { recommendation_id: recommendation.id })
                    }
                  >
                    <FontAwesomeIcon icon={faPlay} />
                    {recommendation.saved ? 'Waiting for EspressoRL' : 'Apply'}
                  </button>
                </div>
              </div>
              <p className='text-xs opacity-70'>
                Move your grinder manually to the target setting after applying.
              </p>
            </div>
          ) : hasUnifiedIntent ? (
            <div className='space-y-3'>
              <div className='grid grid-cols-2 gap-3 xl:grid-cols-4'>
                <StatCard label='Grind' value={currentGrindValue} sublabel='Keep current' />
                <StatCard
                  label='Dose'
                  value={formatNumber(settings.rlDoseTargetG, 1, ' g')}
                  sublabel='Keep current'
                />
                <StatCard
                  label='Next live ratio'
                  value={`${formatNumber(settings.rlUnifiedIntentRatio, 2)}x`}
                  sublabel={estLiveYieldG !== undefined ? `~${estLiveYieldG.toFixed(1)} g est.` : ''}
                  tone='primary'
                />
                <StatCard
                  label='Max pressure'
                  value={formatNumber(settings.rlUnifiedIntentMaxP, 1, ' bar')}
                  sublabel={unifiedLiveModeText}
                  tone='primary'
                />
              </div>
              <p className='text-sm opacity-75'>
                No grinder or dose change needed — pull your next shot and Live Assist will
                automatically apply this style target
                {unifiedRegimeText ? ` (${unifiedRegimeText})` : ''}.
              </p>
            </div>
          ) : !isFullAdaptive && settings.rlUnifiedLastRegime === 'profile_locked_hold' ? (
            <div className='space-y-3'>
              <div className='grid grid-cols-2 gap-3 sm:grid-cols-2'>
                <StatCard label='Grind' value={currentGrindValue} sublabel='Keep current' />
                <StatCard
                  label='Dose'
                  value={formatNumber(settings.rlDoseTargetG, 1, ' g')}
                  sublabel='Keep current'
                />
              </div>
              <p className='text-sm opacity-75'>
                Keep your current grind and dose — the recipe is dialed in for this profile. Pull
                another shot or lock it in with <strong>Use best recipe</strong>.
              </p>
            </div>
          ) : fallbackNoticeText ? (
            <div className='alert alert-warning text-sm'>{fallbackNoticeText}</div>
          ) : (
            <div className='bg-base-200/60 rounded-md p-4 text-sm opacity-70'>
              Pull a valid shot in this context. After each proposed shot, compare it with the
              requested anchor.
            </div>
          )}
        </div>
      </Panel>

      <Panel title='Progress'>
        <div className='grid grid-cols-1 gap-3 sm:grid-cols-3'>
          <StatCard label='Local shots' value={(settings.rlLocalShotCount ?? 0).toString()} />
          <StatCard label='Optimizer' value='CPBO' tone='primary' />
          <StatCard label='Provider' value={providerLabel(settings.rlProviderMode)} />
        </div>
      </Panel>

      {isLiveAssistCapable && (
        <Panel
          title={
            isOnBoardReady ? 'On-Board Controller (ESP32-S3)' : 'Off-Board Live Assist (MQTT · LAN)'
          }
          subtitle={
            isOnBoardReady
              ? 'Live 4 Hz policy and local CPBO status'
              : 'Live 4 Hz policy running on EspressoRL container'
          }
        >
          <div className='space-y-4'>
            <div className='grid grid-cols-2 gap-3 sm:grid-cols-4'>
              <StatCard label='Dial-In space' value='2D (Grind / Dose)' />
              {isOnBoardReady ? (
                <StatCard
                  label='CPBO pairs'
                  value={`${settings.rlOnBoardCpboComparisons ?? 0} (${settings.rlOnBoardCpboPoints ?? 0} pts)`}
                />
              ) : (
                <StatCard label='Taste comparisons' value={`${actorHistoryPairs}`} />
              )}
              {isOnBoardReady ? (
                <StatCard
                  label='Last Actor / CPBO'
                  value={`${settings.rlOnBoardLastMpcUs ?? 0} µs / ${settings.rlOnBoardLastCpboMs ?? 0} ms`}
                />
              ) : (
                <StatCard
                  label='Last Actor tick'
                  value={`${settings.rlOnBoardLastMpcUs ?? 0} µs`}
                />
              )}
              {isOnBoardReady ? (
                <StatCard
                  label='Persistence / Policy'
                  value={`${settings.rlOnBoardPersisted ? 'Saved' : 'Empty'} · ${settings.rlOnBoardPriorLoaded ? 'Models Loaded' : '2D BO Fallback'}`}
                  tone={settings.rlOnBoardPersisted ? 'success' : 'neutral'}
                />
              ) : (
                <StatCard
                  label='Policy / Lease'
                  value={`${settings.rlOnBoardPriorLoaded ? 'Models Loaded' : '2D BO Fallback'} · 750 ms`}
                  tone={settings.rlOnBoardPriorLoaded ? 'success' : 'neutral'}
                />
              )}
            </div>

            {onBoardLive && (
              <div className='bg-base-200/60 space-y-2 rounded-md p-3 text-sm'>
                <div className='flex items-center justify-between'>
                  <span className='font-medium'>
                    {onBoardLive.active ? 'Live Shot Telemetry' : 'Last Shot Lease Summary'}
                  </span>
                  <StatusPill tone={onBoardLive.shadowOnly ? 'success' : 'warning'}>
                    {onBoardLive.shadowOnly ? 'SHADOW' : 'LIVE'}
                  </StatusPill>
                </div>
                <div className='grid grid-cols-1 gap-x-6 gap-y-1 sm:grid-cols-2'>
                  <InfoRow
                    label='Pressure (base → policy)'
                    value={`${Number(onBoardLive.baseP || 0).toFixed(2)} → ${Number(onBoardLive.mpcP || 0).toFixed(2)} bar`}
                  />
                  <InfoRow
                    label='Flow (base → policy)'
                    value={`${Number(onBoardLive.baseQ || 0).toFixed(2)} → ${Number(onBoardLive.mpcQ || 0).toFixed(2)} ml/s`}
                  />
                  <InfoRow
                    label='Yield stop / latency'
                    value={`${Number(onBoardLive.kfOffset || 0).toFixed(1)} g / ${onBoardLive.mpcUs ?? 0} µs`}
                  />
                  <InfoRow
                    label='Lease (shad / app / rej / exp)'
                    value={`${onBoardLive.shadowCount ?? 0} / ${onBoardLive.appliedCount ?? 0} / ${onBoardLive.rejectedCount ?? 0} / ${onBoardLive.expiredCount ?? 0}`}
                  />
                </div>
              </div>
            )}
          </div>
        </Panel>
      )}

      {drawer === 'advanced' && (
        <Drawer
          title='Advanced Optimizer'
          subtitle='CPBO policy and recipe search space'
          onClose={() => setDrawer(null)}
        >
          <div className='space-y-5'>
            {isLiveAssistCapable && (
              <section className='space-y-3'>
                <h3 className='text-sm font-semibold tracking-wide uppercase'>Live Assist control</h3>
                <div className='bg-base-200/60 space-y-2 rounded-md p-3'>
                  <div className='space-y-0.5'>
                    <div className='text-sm font-medium'>Pump control mode</div>
                    <div className='text-xs opacity-70'>
                      Choose whether Live Assist picks Pressure vs. Flow automatically or locks one
                      control axis (holding the inactive ceiling open at the safety bound).
                    </div>
                  </div>
                  <div
                    className='join grid grid-cols-3'
                    role='group'
                    aria-label='Live Assist pump control mode'
                  >
                    {[
                      { key: 'adaptive', label: 'Adaptive' },
                      { key: 'pressure_only', label: 'Pressure-Only' },
                      { key: 'flow_only', label: 'Flow-Only' },
                    ].map(opt => (
                      <button
                        key={opt.key}
                        type='button'
                        className={`btn btn-sm join-item ${
                          liveAssistPumpMode === opt.key ? 'btn-primary' : 'btn-outline'
                        }`}
                        disabled={busy}
                        aria-pressed={liveAssistPumpMode === opt.key}
                        onClick={() => {
                          if (liveAssistPumpMode !== opt.key) {
                            run('req:rl:onboard:mode', { live_assist_pump_mode: opt.key });
                          }
                        }}
                      >
                        {opt.label}
                      </button>
                    ))}
                  </div>
                </div>
                <label className='bg-base-200/60 flex cursor-pointer items-center justify-between gap-3 rounded-md p-3'>
                  <div className='space-y-0.5'>
                    <div className='text-sm font-medium'>Shadow logging while Live Assist is off</div>
                    <div className='text-xs opacity-70'>
                      Evaluates and logs 4 Hz policy predictions without changing pump setpoints.
                    </div>
                  </div>
                  <input
                    type='checkbox'
                    className='toggle toggle-primary shrink-0'
                    checked={shadowLoggingOn}
                    disabled={busy}
                    onChange={() =>
                      run('req:rl:onboard:mode', { shadow_logging: !shadowLoggingOn })
                    }
                    aria-label='Toggle shadow logging while Live Assist is off'
                  />
                </label>
              </section>
            )}

            {isOnBoardReady && (
              <section className='space-y-3'>
                <div className='flex items-center justify-between gap-2'>
                  <h3 className='text-sm font-semibold tracking-wide uppercase'>
                    On-board RL models
                  </h3>
                  {(rlModels?.actorOverride || rlModels?.h3Override) && (
                    <button
                      type='button'
                      className='btn btn-outline btn-xs'
                      disabled={rlModelBusy || busy}
                      onClick={revertRlModelOverrides}
                    >
                      Revert to bundled
                    </button>
                  )}
                </div>
                <div className='bg-base-200/60 space-y-2 rounded-md p-3 text-xs'>
                  <p className='opacity-80'>
                    Release builds bundle verified models in flash automatically. Upload custom{' '}
                    <code>actor.bin</code> or <code>h3.bin</code> overrides below to test new
                    checkpoints over Wi-Fi without reflashing.
                  </p>
                  <div className='grid grid-cols-1 gap-2 sm:grid-cols-2'>
                    <div className='bg-base-100/70 space-y-1.5 rounded p-2.5'>
                      <div className='flex items-center justify-between gap-2'>
                        <span className='font-semibold'>Policy Actor (actor.bin)</span>
                        <span className='badge badge-xs'>
                          {rlModels?.actorOverride
                            ? 'Override'
                            : rlModels?.modelsLoaded
                              ? 'Bundled'
                              : 'Missing'}
                        </span>
                      </div>
                      <div className='opacity-70'>
                        {rlModels?.actorBytes
                          ? `${(Number(rlModels.actorBytes) / 1024).toFixed(1)} KB active`
                          : 'No verified actor loaded'}
                      </div>
                      <label className='btn btn-outline btn-xs w-full'>
                        {rlModelBusy ? 'Uploading…' : 'Upload actor.bin'}
                        <input
                          type='file'
                          accept='.bin,application/octet-stream'
                          className='hidden'
                          disabled={rlModelBusy || busy}
                          onChange={event => {
                            const file = event.currentTarget.files?.[0];
                            event.currentTarget.value = '';
                            uploadRlModelFile('actor', file);
                          }}
                        />
                      </label>
                    </div>
                    <div className='bg-base-100/70 space-y-1.5 rounded p-2.5'>
                      <div className='flex items-center justify-between gap-2'>
                        <span className='font-semibold'>Preference Encoder (h3.bin)</span>
                        <span className='badge badge-xs'>
                          {rlModels?.h3Override
                            ? 'Override'
                            : rlModels?.modelsLoaded
                              ? 'Bundled'
                              : 'Missing'}
                        </span>
                      </div>
                      <div className='opacity-70'>
                        {rlModels?.h3Bytes
                          ? `${(Number(rlModels.h3Bytes) / 1024).toFixed(1)} KB active`
                          : 'No verified encoder loaded'}
                      </div>
                      <label className='btn btn-outline btn-xs w-full'>
                        {rlModelBusy ? 'Uploading…' : 'Upload h3.bin'}
                        <input
                          type='file'
                          accept='.bin,application/octet-stream'
                          className='hidden'
                          disabled={rlModelBusy || busy}
                          onChange={event => {
                            const file = event.currentTarget.files?.[0];
                            event.currentTarget.value = '';
                            uploadRlModelFile('h3', file);
                          }}
                        />
                      </label>
                    </div>
                  </div>
                  {rlModelNotice && (
                    <div
                      className={`alert py-2 text-xs ${
                        rlModelNotice.tone === 'error' ? 'alert-error' : 'alert-success'
                      }`}
                    >
                      {rlModelNotice.text}
                    </div>
                  )}
                </div>
              </section>
            )}

            <section className='space-y-3'>
              <h3 className='text-sm font-semibold tracking-wide uppercase'>Search policy</h3>
              <div
                className='join join-vertical sm:join-horizontal w-full'
                role='radiogroup'
                aria-label='CPBO search policy'
              >
                {[
                  ['best_incumbent', 'Best incumbent / local'],
                  ['global_previous', 'Previous shot / global'],
                ].map(([value, label]) => {
                  const selected = cpboComparisonDraft === value;
                  return (
                    <button
                      key={value}
                      type='button'
                      role='radio'
                      aria-checked={selected}
                      className={`join-item btn btn-sm min-h-12 w-full min-w-0 whitespace-normal sm:flex-1 ${
                        selected ? 'btn-primary' : 'btn-outline'
                      }`}
                      onClick={() => setCpboComparisonDraft(value)}
                    >
                      {label}
                    </button>
                  );
                })}
              </div>
            </section>

            <section className='space-y-3'>
              <h3 className='text-sm font-semibold tracking-wide uppercase'>Grinder</h3>
              <label className='form-control'>
                <span className='label-text mb-1 text-sm'>Radius from baseline (steps)</span>
                <input
                  type='number'
                  min='0.1'
                  max='1000'
                  step='0.1'
                  className='input input-bordered w-full'
                  value={recipeDomainDraft.grindRadiusSteps}
                  onInput={event =>
                    setRecipeDomainDraft(current => ({
                      ...current,
                      grindRadiusSteps: event.currentTarget.value,
                    }))
                  }
                />
              </label>
            </section>

            <section className='space-y-3'>
              <h3 className='text-sm font-semibold tracking-wide uppercase'>Dose</h3>
              <div className='grid grid-cols-2 gap-3'>
                {[
                  ['doseMinG', 'Minimum (g)'],
                  ['doseMaxG', 'Maximum (g)'],
                ].map(([key, label]) => (
                  <label key={key} className='form-control min-w-0'>
                    <span className='label-text mb-1 text-sm'>{label}</span>
                    <input
                      type='number'
                      min='0.1'
                      max='100'
                      step='0.1'
                      className='input input-bordered w-full min-w-0'
                      value={recipeDomainDraft[key]}
                      onInput={event =>
                        setRecipeDomainDraft(current => ({
                          ...current,
                          [key]: event.currentTarget.value,
                        }))
                      }
                    />
                  </label>
                ))}
              </div>
            </section>

            <section className='space-y-3'>
              <h3 className='text-sm font-semibold tracking-wide uppercase'>Target output</h3>
              <div className='grid grid-cols-2 gap-3'>
                {[
                  ['targetOutputMinG', 'Minimum (g)'],
                  ['targetOutputMaxG', 'Maximum (g)'],
                ].map(([key, label]) => (
                  <label key={key} className='form-control min-w-0'>
                    <span className='label-text mb-1 text-sm'>{label}</span>
                    <input
                      type='number'
                      min='0.1'
                      max='1000'
                      step='0.1'
                      className='input input-bordered w-full min-w-0'
                      value={recipeDomainDraft[key]}
                      onInput={event =>
                        setRecipeDomainDraft(current => ({
                          ...current,
                          [key]: event.currentTarget.value,
                        }))
                      }
                    />
                  </label>
                ))}
              </div>
            </section>

            <div className='grid grid-cols-2 gap-3'>
              <button
                type='button'
                className='btn btn-outline'
                disabled={busy}
                onClick={() => {
                  setRecipeDomainDraft(recipeDomainForm());
                  setCpboComparisonDraft('best_incumbent');
                }}
              >
                Restore defaults
              </button>
              <button
                type='button'
                className='btn btn-primary'
                disabled={busy || !validRecipeDomainForm(recipeDomainDraft, settings.rlDoseTargetG)}
                onClick={async () => {
                  const saved = await run('req:rl:cpbo-config:set', {
                    cpbo_profile_name: 'application',
                    cpbo_comparison_mode: cpboComparisonDraft,
                    recipe_domain: recipeDomainPayload(recipeDomainDraft),
                  });
                  if (saved) {
                    setDrawer(null);
                  }
                }}
              >
                <FontAwesomeIcon icon={faSave} /> Save
              </button>
            </div>
          </div>
        </Drawer>
      )}

      {drawer === 'bean' && (
        <Drawer
          title='Bean Contexts'
          subtitle={contextLabel(activeBean, 'No bean selected')}
          onClose={() => setDrawer(null)}
        >
          <div className='space-y-5'>
            {activeBean && (
              <section className='space-y-3'>
                <h3 className='text-sm font-semibold tracking-wide uppercase'>Selected bean</h3>
                <label className='form-control'>
                  <span className='label-text mb-1 text-sm'>Name</span>
                  <input
                    className='input input-bordered w-full'
                    value={beanEditName}
                    onInput={event => setBeanEditName(event.currentTarget.value)}
                  />
                </label>
                <div className='grid grid-cols-1 gap-2 sm:grid-cols-2'>
                  <button
                    type='button'
                    className='btn btn-primary'
                    disabled={busy || !beanEditName.trim()}
                    onClick={() =>
                      run('req:rl:context:update', { id: activeBean.id, name: beanEditName.trim() })
                    }
                  >
                    <FontAwesomeIcon icon={faSave} /> Save
                  </button>
                  <button
                    type='button'
                    className='btn btn-outline'
                    disabled={busy}
                    onClick={() => run('req:rl:context:start-bag')}
                  >
                    <FontAwesomeIcon icon={faPlus} /> Start next bag
                  </button>
                </div>
              </section>
            )}
            <section className='space-y-3'>
              <h3 className='text-sm font-semibold tracking-wide uppercase'>All bean contexts</h3>
              {sortedContexts(beanContexts, settings.rlBeanContextId).map(context => (
                <div
                  key={context.id}
                  className='border-base-300 flex items-center gap-3 rounded-md border p-3'
                >
                  <div className='min-w-0 flex-1'>
                    <div className='font-medium break-words'>{contextLabel(context)}</div>
                    <div className='text-base-content/60 text-xs capitalize'>
                      {context.status || 'available'}
                    </div>
                  </div>
                  {context.id !== settings.rlBeanContextId && context.status !== 'retired' && (
                    <button
                      type='button'
                      className='btn btn-outline btn-sm'
                      disabled={busy}
                      onClick={() => run('req:rl:context:switch', { id: context.id })}
                    >
                      Use
                    </button>
                  )}
                  <IconButton
                    icon={faTrashCan}
                    label={`Delete ${context.name}`}
                    disabled={busy}
                    onClick={() => {
                      if (window.confirm(`Delete ${contextLabel(context)}?`)) {
                        run('req:rl:context:delete', { id: context.id });
                      }
                    }}
                  />
                </div>
              ))}
            </section>
          </div>
        </Drawer>
      )}

      {drawer === 'grinder' && (
        <Drawer
          title='Grinder Contexts'
          subtitle={activeGrinder?.name || 'No grinder selected'}
          onClose={() => setDrawer(null)}
        >
          <div className='space-y-5'>
            {activeGrinder && (
              <section className='space-y-3'>
                <h3 className='text-sm font-semibold tracking-wide uppercase'>Selected grinder</h3>
                <GrinderFields form={grinderForm} setField={setGrinderField} />
                <button
                  type='button'
                  className='btn btn-primary w-full'
                  disabled={busy || !grinderForm.name.trim()}
                  onClick={() =>
                    run('req:rl:grinder-context:update', {
                      id: activeGrinder.id,
                      ...grinderPayload(grinderForm, { includeName: true }),
                    })
                  }
                >
                  <FontAwesomeIcon icon={faSave} /> Save grinder
                </button>
              </section>
            )}
            <section className='space-y-3'>
              <h3 className='text-sm font-semibold tracking-wide uppercase'>
                All grinder contexts
              </h3>
              {sortedContexts(grinderContexts, settings.rlGrinderContextId).map(context => (
                <div
                  key={context.id}
                  className='border-base-300 flex items-center gap-3 rounded-md border p-3'
                >
                  <div className='min-w-0 flex-1'>
                    <div className='font-medium break-words'>{context.name}</div>
                    <div className='text-base-content/60 text-xs'>
                      {grinderPositionText(context)}
                    </div>
                  </div>
                  {context.id !== settings.rlGrinderContextId && context.status !== 'retired' && (
                    <button
                      type='button'
                      className='btn btn-outline btn-sm'
                      disabled={busy}
                      onClick={() => run('req:rl:grinder-context:switch', { id: context.id })}
                    >
                      Use
                    </button>
                  )}
                  <IconButton
                    icon={faTrashCan}
                    label={`Delete ${context.name}`}
                    disabled={busy}
                    onClick={() => {
                      if (window.confirm(`Delete ${context.name}?`)) {
                        run('req:rl:grinder-context:delete', { id: context.id });
                      }
                    }}
                  />
                </div>
              ))}
            </section>
          </div>
        </Drawer>
      )}

      {drawer === 'taste-goal' && (
        <Drawer
          title='Taste Goal'
          subtitle={`${contextLabel(activeBean)} / ${activeGrinder?.name || 'No grinder selected'}`}
          onClose={() => setDrawer(null)}
        >
          <div className='space-y-5'>
            <div
              className='border-base-300 grid grid-cols-2 overflow-hidden rounded-md border'
              role='group'
              aria-label='Taste goal mode'
            >
              {[
                ['balanced', 'Balanced'],
                ['custom', 'Custom'],
              ].map(([mode, label]) => (
                <button
                  key={mode}
                  type='button'
                  className={`h-11 px-3 font-medium ${
                    tasteGoalDraft.mode === mode
                      ? 'bg-primary text-primary-content'
                      : 'bg-base-100 hover:bg-base-200'
                  }`}
                  onClick={() =>
                    setTasteGoalDraft(
                      mode === 'balanced'
                        ? { ...BALANCED_TASTE_GOAL, targets: {} }
                        : {
                            schema_version: 1,
                            mode: 'custom',
                            targets: { ...(tasteGoalDraft.targets || {}) },
                          },
                    )
                  }
                >
                  {label}
                </button>
              ))}
            </div>

            {tasteGoalDraft.mode === 'custom' &&
              TASTE_TAG_GROUPS.map(group => (
                <section key={group.key} className='space-y-3'>
                  <h3 className='text-sm font-semibold tracking-wide uppercase'>{group.label}</h3>
                  {group.tags.map(tag => (
                    <div key={tag.value} className='space-y-2'>
                      <div className='text-sm font-medium'>{tag.label}</div>
                      <div className='border-base-300 grid grid-cols-4 overflow-hidden rounded-md border'>
                        {TASTE_LEVELS.map((level, index) => {
                          const selected =
                            (tasteGoalDraft.targets?.[tag.value] || 'unspecified') === level;
                          return (
                            <button
                              key={level}
                              type='button'
                              className={`min-w-0 px-1 py-2 text-xs font-medium sm:text-sm ${
                                selected
                                  ? 'bg-primary text-primary-content'
                                  : 'bg-base-100 hover:bg-base-200'
                              }`}
                              onClick={() =>
                                setTasteGoalDraft(current =>
                                  setTasteGoalTarget(current, tag.value, level),
                                )
                              }
                            >
                              {TASTE_LEVEL_LABELS[index]}
                            </button>
                          );
                        })}
                      </div>
                    </div>
                  ))}
                </section>
              ))}

            <button
              type='button'
              className='btn btn-primary w-full'
              disabled={
                busy ||
                (tasteGoalDraft.mode === 'custom' &&
                  Object.keys(tasteGoalDraft.targets || {}).length === 0)
              }
              onClick={async () => {
                const saved = await run('req:rl:taste-goal:set', { taste_goal: tasteGoalDraft });
                if (saved) {
                  setDrawer(null);
                }
              }}
            >
              <FontAwesomeIcon icon={faSave} /> Save taste goal
            </button>
          </div>
        </Drawer>
      )}

      {dialog === 'bean-create' && (
        <Modal title='Add Bean Context' onClose={() => setDialog(null)}>
          <form
            className='space-y-4'
            onSubmit={async event => {
              event.preventDefault();
              await run('req:rl:context:start-bean', { name: beanName.trim() });
              setDialog(null);
            }}
          >
            <label className='form-control'>
              <span className='label-text mb-1 text-sm'>Bean name</span>
              <input
                className='input input-bordered w-full'
                value={beanName}
                onInput={event => setBeanName(event.currentTarget.value)}
                autocomplete='off'
                autofocus
                required
              />
            </label>
            <button
              type='submit'
              className='btn btn-primary w-full'
              disabled={busy || !beanName.trim()}
            >
              <FontAwesomeIcon icon={faPlus} /> Add bean
            </button>
          </form>
        </Modal>
      )}

      {dialog === 'grinder-create' && (
        <Modal title='Add Grinder Context' onClose={() => setDialog(null)}>
          <form
            className='space-y-4'
            onSubmit={async event => {
              event.preventDefault();
              await run(
                'req:rl:grinder-context:create',
                grinderPayload(grinderForm, { includeName: true, create: true }),
              );
              setDialog(null);
            }}
          >
            <GrinderFields form={grinderForm} setField={setGrinderField} />
            <button
              type='submit'
              className='btn btn-primary w-full'
              disabled={busy || !grinderForm.name.trim()}
            >
              <FontAwesomeIcon icon={faPlus} /> Add grinder
            </button>
          </form>
        </Modal>
      )}
    </div>
  );
}
