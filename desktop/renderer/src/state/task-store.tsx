import React, { createContext, useCallback, useContext, useEffect, useMemo, useRef, useState } from 'react';
import type { DesktopSettings, OpenedResult, ResultSummary, SolutionRecord, TaskDraft, TaskEvent, TaskRuntimeState, TaskSnapshot, SolvePhase } from '../../../shared/contracts';
import { createEmptySummary } from '../../../shared/contracts';
import { createDefaultSolverConfig, validateSolverConfigForm, type SolverConfigForm } from '../../../shared/solver-config';
import { stepForRuntime, type PrimaryNavigationTab, type WorkspaceStep } from './workspace-model';

export type NavigationTab = PrimaryNavigationTab;
export interface TaskState {
  currentTab: NavigationTab; setCurrentTab(tab: NavigationTab): void;
  workspaceStep: WorkspaceStep; setWorkspaceStep(step: WorkspaceStep): void;
  draft: TaskDraft; setDraft(value: Partial<TaskDraft> | ((previous: TaskDraft) => TaskDraft)): void;
  setConfig(value: SolverConfigForm | ((previous: SolverConfigForm) => SolverConfigForm)): void;
  validationErrors: Record<string, string>; setValidationErrors(value: Record<string, string>): void;
  runtimeState: TaskRuntimeState; pauseRefresh: boolean; setPauseRefresh(value: boolean): void;
  phase?: SolvePhase; startedAt?: string; lastSolutionReceivedAt?: string;
  snapshot: TaskSnapshot | null; solutions: SolutionRecord[]; summary: ResultSummary; events: TaskEvent[];
  visibleSolutions: SolutionRecord[]; visibleSummary: ResultSummary; openedResult: OpenedResult | null;
  settings: DesktopSettings; themeMode: 'light' | 'dark'; historicalResultsLoaded: boolean;
  startTask(): Promise<void>; stopTask(): Promise<void>; clearLogs(): void;
  updateSettings(value: DesktopSettings): Promise<void>;
  loadExternalResults(filePath: string, records: SolutionRecord[], summary: ResultSummary): void;
  clearExternalResult(): void; copyTaskAsDraft(): void;
}

const defaultSettings: DesktopSettings = { theme: 'system', cliPath: '', defaultOutputDirectory: '', refreshIntervalMs: 500 };
const realtimePreviewLimit = 5000;
const TaskContext = createContext<TaskState | null>(null);

export const TaskProvider: React.FC<{ children: React.ReactNode; initialDraft?: Partial<TaskDraft>; initialRecords?: SolutionRecord[]; initialEvents?: TaskEvent[] }> = ({ children, initialDraft, initialRecords = [], initialEvents = [] }) => {
  const initialConfig = initialDraft?.config ?? createDefaultSolverConfig();
  const [currentTab, setCurrentTab] = useState<NavigationTab>('workspace');
  const [workspaceStep, setWorkspaceStep] = useState<WorkspaceStep>('data');
  const [draft, setDraftState] = useState<TaskDraft>({ config: initialConfig, outputParentPath: initialDraft?.outputParentPath ?? '' });
  const [validationErrors, setValidationErrors] = useState<Record<string, string>>({});
  const [runtimeState, setRuntimeState] = useState<TaskRuntimeState>('idle');
  const [pauseRefresh, setPauseRefreshState] = useState(false);
  const [frozenView, setFrozenView] = useState<{ solutions: SolutionRecord[]; summary: ResultSummary } | null>(null);
  const [snapshot, setSnapshot] = useState<TaskSnapshot | null>(null);
  const [solutions, setSolutions] = useState<SolutionRecord[]>(initialRecords);
  const [summary, setSummary] = useState<ResultSummary>(createEmptySummary());
  const [events, setEvents] = useState<TaskEvent[]>(initialEvents);
  const [openedResult, setOpenedResult] = useState<OpenedResult | null>(null);
  const [settings, setSettings] = useState<DesktopSettings>(defaultSettings);
  const startedRef = useRef(false);
  const activeTaskId = useRef<string | null>(null);
  const retiredTaskIds = useRef(new Set<string>());
  const pendingStart = useRef(false);
  const acceptEvents = useRef(true);
  const receivedEvents = useRef(0);
  const runtimeRef = useRef<TaskRuntimeState>('idle');
  const [phase, setPhase] = useState<SolvePhase>();
  const [startedAt, setStartedAt] = useState<string>();
  const [lastSolutionReceivedAt, setLastSolutionReceivedAt] = useState<string>();

  const setDraft = useCallback((value: Partial<TaskDraft> | ((previous: TaskDraft) => TaskDraft)) => setDraftState((previous) => typeof value === 'function' ? value(previous) : { ...previous, ...value }), []);
  const setConfig = useCallback((value: SolverConfigForm | ((previous: SolverConfigForm) => SolverConfigForm)) => setDraftState((previous) => ({ ...previous, config: typeof value === 'function' ? value(previous.config) : value })), []);
  const setPauseRefresh = useCallback((value: boolean) => {
    setPauseRefreshState(value);
    setFrozenView(value ? { solutions, summary } : null);
  }, [solutions, summary]);

  useEffect(() => {
    if (!window.rtkDesktop?.getSettings) return;
    void window.rtkDesktop.getSettings().then((loaded) => {
      setSettings(loaded);
      setDraftState((previous) => previous.outputParentPath ? previous : { ...previous, outputParentPath: loaded.defaultOutputDirectory });
    }).catch(() => undefined);
  }, []);
  useEffect(() => {
    if (!window.rtkDesktop?.onTaskEvent) return;
    return window.rtkDesktop.onTaskEvent((event) => {
      if (!acceptEvents.current) return;
      if (retiredTaskIds.current.has(event.taskId)) return;
      if (activeTaskId.current === null) {
        if (pendingStart.current && event.state !== 'starting' && event.state !== 'validating') return;
        activeTaskId.current = event.taskId;
      }
      if (event.taskId !== activeTaskId.current) return;
      receivedEvents.current += 1;
      const { records: _records, finalRecords: _finalRecords, ...light } = event;
      setEvents((previous) => {
        const items = [...previous, light];
        if (items.length <= 2000) return items;
        const bounded = items.slice(-2000);
        bounded[0] = { taskId: event.taskId, timestamp: event.timestamp, type: 'log', message: '日志历史已截断，仅保留最近 2,000 条' };
        return bounded;
      });
      if (event.phase) setPhase(event.phase);
      if (event.startedAt) setStartedAt(event.startedAt);
      if (event.lastSolutionReceivedAt) setLastSolutionReceivedAt(event.lastSolutionReceivedAt);
      setSnapshot((previous) => ({ ...(previous?.taskId === event.taskId ? previous : { taskId: event.taskId, state: 'idle', summary: createEmptySummary(), solutions: [], events: [] }),
        ...(event.state ? { state: event.state } : {}), ...(event.summary ? { summary: event.summary } : {}),
        ...(event.phase ? { phase: event.phase } : {}), ...(event.startedAt ? { startedAt: event.startedAt } : {}),
        ...(event.lastSolutionReceivedAt ? { lastSolutionReceivedAt: event.lastSolutionReceivedAt } : {}),
        ...(event.transport ? { transport: { ...(previous?.transport ?? {}), [event.transport.station]: event.transport } } : {}),
        ...(event.termination ? { termination: event.termination } : {}),
        ...(event.inputMode ? { inputMode: event.inputMode } : {}),
        ...(event.type === 'error' ? { error: event.message } : {}),
      }));
      if (event.finalRecords) setSolutions(event.finalRecords);
      else if (event.records?.length) setSolutions((previous) => {
        const next = [...previous, ...event.records!];
        return event.inputMode === 'tcp' ? next.slice(-realtimePreviewLimit) : next;
      });
      if (event.summary) setSummary(event.summary);
      if (event.state) {
        if (event.state === 'starting' || event.state === 'running') startedRef.current = true;
        if (event.state === 'completed' || event.state === 'failed') {
          setPauseRefreshState(false);
          setFrozenView(null);
        }
        runtimeRef.current = event.state;
        setRuntimeState(event.state);
        setWorkspaceStep(stepForRuntime(event.state, startedRef.current));
      }
    });
  }, []);

  const startTask = useCallback(async () => {
    const errors = Object.fromEntries(Object.entries(validateSolverConfigForm(draft.config)).map(([key, value]) => [`config.${key}`, value]));
    if (!draft.outputParentPath.trim()) errors.outputParentPath = '请选择输出目录';
    setValidationErrors(errors);
    if (Object.keys(errors).length || !window.rtkDesktop?.startTask) { setWorkspaceStep('review'); return; }
    const previous = { solutions, summary, snapshot };
    if (activeTaskId.current) retiredTaskIds.current.add(activeTaskId.current);
    startedRef.current = false; activeTaskId.current = null; pendingStart.current = true;
    acceptEvents.current = true; receivedEvents.current = 0; runtimeRef.current = 'validating';
    setPhase(undefined); setStartedAt(undefined); setLastSolutionReceivedAt(undefined);
    setSnapshot(null); setEvents([]);
    setRuntimeState('validating');
    setSolutions([]); setSummary(createEmptySummary()); setPauseRefreshState(false); setFrozenView(null);
    try {
      const result = await window.rtkDesktop.startTask(draft);
      pendingStart.current = false;
      if (activeTaskId.current && activeTaskId.current !== result.taskId) return;
      activeTaskId.current = result.taskId;
      const state = receivedEvents.current ? runtimeRef.current : result.state;
      runtimeRef.current = state;
      setSnapshot((current) => ({ ...result, ...(current?.taskId === result.taskId ? current : {}), state,
        configPath: result.configPath, outputPath: result.outputPath, baseStation: result.baseStation }));
      setSolutions((current) => current.length >= result.solutions.length ? current : result.solutions);
      setSummary((current) => current.totalEpochs >= result.summary.totalEpochs ? current : result.summary);
      setRuntimeState(state);
      if (state === 'running' || state === 'starting') startedRef.current = true;
      if (result.phase && !receivedEvents.current) setPhase(result.phase);
      if (result.startedAt) setStartedAt((current) => current ?? result.startedAt);
      if (result.lastSolutionReceivedAt) setLastSolutionReceivedAt((current) => current ?? result.lastSolutionReceivedAt);
      setWorkspaceStep(stepForRuntime(state, startedRef.current));
    } catch (error: any) {
      pendingStart.current = false;
      if (!receivedEvents.current) { setSolutions(previous.solutions); setSummary(previous.summary); setSnapshot(previous.snapshot); }
      runtimeRef.current = 'failed';
      setRuntimeState('failed'); setWorkspaceStep('review');
      setEvents((items) => [...items, { taskId: 'error', timestamp: new Date().toISOString(), type: 'error', message: error?.message ?? '启动任务失败' }]);
    }
  }, [draft, solutions, summary, snapshot]);

  const stopTask = useCallback(async () => {
    if (!window.rtkDesktop?.stopTask) return;
    runtimeRef.current = 'stopping'; setRuntimeState('stopping');
    const result = await window.rtkDesktop.stopTask();
    if (result && result.taskId === activeTaskId.current) {
      const state = ['completed', 'failed'].includes(runtimeRef.current) ? runtimeRef.current : result.state;
      setSnapshot((current) => ({ ...result, ...(current?.taskId === result.taskId ? current : {}), state }));
      runtimeRef.current = state; setRuntimeState(state);
    }
  }, []);
  const clearLogs = useCallback(() => setEvents([]), []);
  const updateSettings = useCallback(async (value: DesktopSettings) => { setSettings(value); if (window.rtkDesktop?.saveSettings) await window.rtkDesktop.saveSettings(value); }, []);
  const loadExternalResults = useCallback((filePath: string, records: SolutionRecord[], value: ResultSummary) => {
    setOpenedResult({ filePath, loadedAt: new Date().toISOString(), records, summary: value });
  }, []);
  const clearExternalResult = useCallback(() => setOpenedResult(null), []);
  const copyTaskAsDraft = useCallback(() => {
    if (activeTaskId.current) retiredTaskIds.current.add(activeTaskId.current);
    acceptEvents.current = false; activeTaskId.current = null; pendingStart.current = false;
    runtimeRef.current = 'idle'; setPhase(undefined); setStartedAt(undefined); setLastSolutionReceivedAt(undefined);
    setCurrentTab('workspace'); setWorkspaceStep('data'); setRuntimeState('idle');
    setSnapshot(null); setSolutions([]); setSummary(createEmptySummary()); setEvents([]);
    setValidationErrors({}); setPauseRefreshState(false); setFrozenView(null); startedRef.current = false;
  }, []);
  const themeMode = useMemo<'light' | 'dark'>(() => settings.theme === 'light' ? 'light' : settings.theme === 'dark' ? 'dark' : window.matchMedia?.('(prefers-color-scheme: dark)').matches ? 'dark' : 'light', [settings.theme]);
  const visibleSolutions = frozenView?.solutions ?? solutions;
  const visibleSummary = frozenView?.summary ?? summary;
  const historicalResultsLoaded = Boolean(openedResult) || initialRecords.length > 0;
  const value = useMemo<TaskState>(() => ({ currentTab, setCurrentTab, workspaceStep, setWorkspaceStep, draft, setDraft, setConfig, validationErrors, setValidationErrors, runtimeState, pauseRefresh, setPauseRefresh, snapshot, phase, startedAt, lastSolutionReceivedAt, solutions, summary, events, visibleSolutions, visibleSummary, openedResult, settings, themeMode, historicalResultsLoaded, startTask, stopTask, clearLogs, updateSettings, loadExternalResults, clearExternalResult, copyTaskAsDraft }), [currentTab, workspaceStep, draft, setDraft, setConfig, validationErrors, runtimeState, pauseRefresh, setPauseRefresh, snapshot, phase, startedAt, lastSolutionReceivedAt, solutions, summary, events, visibleSolutions, visibleSummary, openedResult, settings, themeMode, historicalResultsLoaded, startTask, stopTask, clearLogs, updateSettings, loadExternalResults, clearExternalResult, copyTaskAsDraft]);
  return <TaskContext.Provider value={value}>{children}</TaskContext.Provider>;
};

export const useTaskStore = (): TaskState => { const context = useContext(TaskContext); if (!context) throw new Error('useTaskStore must be used within a TaskProvider'); return context; };
