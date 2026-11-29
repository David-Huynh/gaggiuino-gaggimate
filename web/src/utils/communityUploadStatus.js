export function isOnBoardCommunityUpload(settings) {
  return (
    settings?.rlProviderMode === 'on_board' ||
    settings?.communityUploadStorageBackend === 'onboard_littlefs'
  );
}

export function communityUploadPipelineText(settings) {
  if (!settings?.rlCommunityUploadEnabled) {
    return 'Disabled';
  }
  if (isOnBoardCommunityUpload(settings)) {
    const status = String(settings?.communityUploadStatus || '');
    if (status === 'syncing') {
      return settings?.communityUploadConfigured ? 'Syncing' : 'Registering while idle';
    }
    if (status === 'retrying' || Number(settings?.communityUploadRetryCount || 0) > 0) {
      return 'Retrying';
    }
    if (status === 'attention') {
      return 'Attention needed';
    }
    if (settings?.communityUploadEffective) {
      return settings?.communityUploadConfigured ? 'Ready (direct)' : 'Registering while idle';
    }
    return 'Ready (direct)';
  }
  if (settings?.communityUploadEffective) {
    return Number(settings?.communityUploadRetryCount || 0) > 0 ? 'Retrying' : 'Ready';
  }
  return 'Waiting for EspressoRL container';
}

export function communityUploadStorageText(settings) {
  if (isOnBoardCommunityUpload(settings)) {
    return settings?.communityUploadStorageAvailable
      ? 'Local queue (LittleFS)'
      : 'Local storage unavailable';
  }
  return settings?.communityUploadStorageAvailable
    ? settings?.communityUploadStorageBackend || 'Container'
    : 'Waiting for container';
}

export function communityUploadQueueText(settings) {
  return `${settings?.communityUploadPendingCount ?? 0} pending / ${
    settings?.communityUploadRetryCount ?? 0
  } retry / ${settings?.communityUploadRejectedCount ?? 0} rejected`;
}
