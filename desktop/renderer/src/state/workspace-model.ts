import type { TaskRuntimeState } from '../../../shared/contracts';

export type WorkspaceStep = 'data' | 'solver' | 'review' | 'monitor' | 'result';
export type PrimaryNavigationTab = 'workspace' | 'results' | 'logs' | 'settings';

export const stepForRuntime = (state: TaskRuntimeState, hasStarted: boolean): WorkspaceStep => {
  if (state === 'completed') return 'result';
  if (state === 'failed') return hasStarted ? 'result' : 'review';
  if (state === 'validating' || state === 'starting' || state === 'running' || state === 'stopping') return 'monitor';
  return 'data';
};
