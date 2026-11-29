import test from 'node:test';
import assert from 'node:assert/strict';
import {
  communityUploadPipelineText,
  communityUploadQueueText,
  communityUploadStorageText,
  isOnBoardCommunityUpload,
} from './communityUploadStatus.js';

test('communityUploadStatus distinguishes direct on-board delivery from off-board container delivery', () => {
  assert.equal(
    communityUploadPipelineText({ rlCommunityUploadEnabled: false, rlProviderMode: 'on_board' }),
    'Disabled',
  );

  assert.equal(
    isOnBoardCommunityUpload({ rlProviderMode: 'on_board' }),
    true,
  );
  assert.equal(
    communityUploadPipelineText({
      rlCommunityUploadEnabled: true,
      rlProviderMode: 'on_board',
      communityUploadEffective: true,
      communityUploadConfigured: false,
      communityUploadStatus: 'syncing',
    }),
    'Registering while idle',
  );
  assert.equal(
    communityUploadPipelineText({
      rlCommunityUploadEnabled: true,
      rlProviderMode: 'on_board',
      communityUploadEffective: true,
      communityUploadConfigured: true,
      communityUploadStatus: 'ready',
    }),
    'Ready (direct)',
  );
  assert.equal(
    communityUploadPipelineText({
      rlCommunityUploadEnabled: true,
      rlProviderMode: 'on_board',
      communityUploadEffective: true,
      communityUploadConfigured: true,
      communityUploadRetryCount: 2,
    }),
    'Retrying',
  );
  assert.equal(
    communityUploadStorageText({
      rlProviderMode: 'on_board',
      communityUploadStorageAvailable: true,
      communityUploadStorageBackend: 'onboard_littlefs',
    }),
    'Local queue (LittleFS)',
  );

  // Off-board container mode keeps original container wording.
  assert.equal(
    communityUploadPipelineText({
      rlCommunityUploadEnabled: true,
      rlProviderMode: 'off_board',
      communityUploadEffective: false,
    }),
    'Waiting for EspressoRL container',
  );
  assert.equal(
    communityUploadStorageText({
      rlProviderMode: 'off_board',
      communityUploadStorageAvailable: false,
    }),
    'Waiting for container',
  );
  assert.equal(
    communityUploadQueueText({
      communityUploadPendingCount: 3,
      communityUploadRetryCount: 1,
      communityUploadRejectedCount: 0,
    }),
    '3 pending / 1 retry / 0 rejected',
  );
});
