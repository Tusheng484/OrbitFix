export type TaskRuntimeState =
  | 'idle'
  | 'validating'
  | 'starting'
  | 'running'
  | 'stopping'
  | 'completed'
  | 'failed';

const taskRuntimeStates: readonly TaskRuntimeState[] = [
  'idle',
  'validating',
  'starting',
  'running',
  'stopping',
  'completed',
  'failed',
];

export const isTaskRuntimeState = (value: string): value is TaskRuntimeState =>
  taskRuntimeStates.includes(value as TaskRuntimeState);

export interface SolutionRecord {
  epoch?: number;
  timestamp: string;
  status: 'fixed' | 'float' | 'dgnss' | 'spp' | 'invalid';
  latitude?: number;
  longitude?: number;
  height?: number;
  ratio?: number;
  nis?: number;
  phaseRmsM?: number;
  codeRmsM?: number;
  refSat?: string;
  ambiguities?: number;
  ecef?: [number, number, number];
  enu?: [number, number, number];
  fixReason?: string;
  fixedSystems?: string;
  reasons?: string[];
}

export type SolvePhase = 'loading_navigation' | 'solving' | 'finalizing';
export type TaskInputMode = 'file' | 'tcp';
export interface SolveSummary {
  status: 'completed';
  termination?: 'stop_requested' | 'duration_elapsed';
  total_epochs: number; fixed_solutions: number; float_solutions: number;
  dgnss_solutions: number; spp_solutions: number; invalid_solutions: number;
  [key: string]: unknown;
}
type SolveEnvelope = { schema: 'rtk.solve.events'; version: 1 };
export type SolveEvent = SolveEnvelope & (
  | { type: 'started'; config_digest: string; runtime_output: { console_output: boolean; events: 'jsonl' } }
  | { type: 'phase'; phase: SolvePhase }
  | { type: 'solution'; seq: number; solution: Record<string, unknown> }
  | { type: 'transport'; station: 'base' | 'rover'; state: 'connecting' | 'connected' | 'retrying' | 'receiving' | 'stopped'; generation: number; bytes_received: number; reconnects: number; diagnostics: number; host?: string; port?: number; data_kind?: string; observation_epochs?: number; ephemerides?: number }
  | { type: 'completed'; summary: SolveSummary }
  | { type: 'error'; message: string }
);

export interface TaskEvent {
  taskId: string;
  timestamp: string;
  type: 'state' | 'progress' | 'log' | 'error';
  message: string;
  state?: TaskRuntimeState;
  records?: SolutionRecord[];
  finalRecords?: SolutionRecord[];
  summary?: ResultSummary;
  phase?: SolvePhase;
  startedAt?: string;
  lastSolutionReceivedAt?: string;
  transport?: Extract<SolveEvent, { type: 'transport' }>;
  termination?: 'stop_requested' | 'duration_elapsed';
  inputMode?: TaskInputMode;
}

export interface ResultSummary {
  totalEpochs: number;
  fixedEpochs: number;
  floatEpochs: number;
  dgnssEpochs: number;
  sppEpochs: number;
  invalidEpochs: number;
}

export interface OpenedResult {
  filePath: string;
  loadedAt: string;
  records: SolutionRecord[];
  summary: ResultSummary;
}

export interface ResultCursor {
  format: OutputFormat;
  byteOffset: number;
  line: number;
  header?: string[];
}

export interface ReadDelta {
  records: SolutionRecord[];
  events: TaskEvent[];
  cursor: ResultCursor;
}

export interface TaskSnapshot {
  taskId: string;
  state: TaskRuntimeState;
  summary: ResultSummary;
  solutions: SolutionRecord[];
  events: TaskEvent[];
  configPath?: string;
  outputPath?: string;
  stopFilePath?: string;
  error?: string;
  phase?: SolvePhase;
  startedAt?: string;
  lastSolutionReceivedAt?: string;
  baseStation?: import('./solver-config').BaseStationForm | null;
  transport?: { base?: Extract<SolveEvent, { type: 'transport' }>; rover?: Extract<SolveEvent, { type: 'transport' }> };
  termination?: 'stop_requested' | 'duration_elapsed';
  transportSummary?: unknown;
  inputMode?: TaskInputMode;
}

export type OutputFormat = import('./solver-config').OutputFormat;

export interface TaskDraft {
  config: import('./solver-config').SolverConfigForm;
  outputParentPath: string;
}

export interface ValidationResult {
  valid: boolean;
  errors: Record<string, string>;
}

export type DesktopTheme = 'system' | 'light' | 'dark';

export interface DesktopSettings {
  theme: DesktopTheme;
  cliPath: string;
  defaultOutputDirectory: string;
  refreshIntervalMs: number;
}

export type FilePickerKind = 'config' | 'observation' | 'orbit' | 'executable' | 'result' | 'navigation';

export interface RtkDesktopApi {
  pickFile(kind?: FilePickerKind): Promise<string | undefined>;
  pickDirectory(): Promise<string | undefined>;
  loadConfig(filePath: string): Promise<string>;
  saveConfigCopy(content: string): Promise<string | undefined>;
  startTask(draft: TaskDraft): Promise<TaskSnapshot>;
  stopTask(): Promise<TaskSnapshot | undefined>;
  onTaskEvent(listener: (event: TaskEvent) => void): () => void;
  getSettings(): Promise<DesktopSettings>;
  saveSettings(settings: DesktopSettings): Promise<DesktopSettings>;
  readResultFile(filePath: string, baseStation?: import('./solver-config').BaseStationForm | null): Promise<{ records: SolutionRecord[]; summary: ResultSummary }>;
}

export const createEmptySummary = (): ResultSummary => ({
  totalEpochs: 0,
  fixedEpochs: 0,
  floatEpochs: 0,
  dgnssEpochs: 0,
  sppEpochs: 0,
  invalidEpochs: 0,
});
