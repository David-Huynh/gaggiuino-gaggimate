import PropTypes from 'prop-types';
import { FontAwesomeIcon } from '@fortawesome/react-fontawesome';
import { faRectangleList } from '@fortawesome/free-solid-svg-icons/faRectangleList';
import { faRotate } from '@fortawesome/free-solid-svg-icons/faRotate';
import { AUTO_TUNING_MODES, autoTuningModeLabel } from '../../utils/autoTuningModes.js';

const MODE_BUTTON_CLASS = {
  [AUTO_TUNING_MODES.OFF]: 'btn-outline opacity-75',
  [AUTO_TUNING_MODES.DIAL_IN]: 'btn-primary',
  [AUTO_TUNING_MODES.BOTH]: 'btn-secondary',
  [AUTO_TUNING_MODES.LIVE_ASSIST]: 'btn-warning',
};

export function OptimizationStrip({
  beanContextName,
  mode,
  canCycle,
  disabled = false,
  onCycleMode,
}) {
  const label = autoTuningModeLabel(mode);
  const toneClass = MODE_BUTTON_CLASS[mode] || MODE_BUTTON_CLASS[AUTO_TUNING_MODES.OFF];
  const subtitle =
    beanContextName || (mode === AUTO_TUNING_MODES.LIVE_ASSIST ? 'Assist only' : 'No bean selected');

  return (
    <div className='bg-base-200/70 flex h-10 w-full shrink-0 items-center gap-2 rounded-md px-3'>
      <a href='/autotuning' className='flex min-w-0 flex-1 items-center gap-2'>
        <FontAwesomeIcon icon={faRectangleList} className='text-base-content/50 text-xs' />
        <span className='flex min-w-0 flex-col leading-tight'>
          <span className='text-base-content/50 text-[0.55rem] font-semibold tracking-[0.16em] uppercase'>
            Auto Tuning
          </span>
          <span className='text-base-content truncate text-xs font-semibold'>{subtitle}</span>
        </span>
      </a>
      <button
        type='button'
        className={`btn btn-xs shrink-0 gap-1.5 ${toneClass}`}
        onClick={onCycleMode}
        disabled={disabled || !canCycle}
        aria-label={`Auto Tuning mode: ${label}. Click to cycle mode`}
        title={`Mode: ${label} (click to cycle)`}
      >
        <span>{label}</span>
        <FontAwesomeIcon icon={faRotate} className='text-[0.6rem] opacity-70' />
      </button>
    </div>
  );
}

OptimizationStrip.propTypes = {
  beanContextName: PropTypes.string,
  mode: PropTypes.string.isRequired,
  canCycle: PropTypes.bool.isRequired,
  disabled: PropTypes.bool,
  onCycleMode: PropTypes.func.isRequired,
};
