import { execFile, spawn as nodeSpawn } from 'node:child_process';
import { writeFile } from 'node:fs/promises';
import type { Readable } from 'node:stream';
import { StringDecoder } from 'node:string_decoder';
import { createTaskSnapshot } from './config';
import { initialCursor, parseSolutionRecord, readAppendedResults, readResultFile } from './result-reader';
import { SolveEventParser, SolveProtocolError } from './solve-event-parser';
import { createEmptySummary, type ResultSummary, type SolutionRecord, type SolveEvent, type SolveSummary, type TaskDraft, type TaskEvent, type TaskRuntimeState, type TaskSnapshot } from '../shared/contracts';

export interface ManagedChildProcess {
  readonly stdout: Pick<Readable, 'on'>;
  readonly stderr: Pick<Readable, 'on'>;
  on(event: 'error', listener: (error: Error) => void): unknown;
  on(event: 'close', listener: (code: number | null, signal: NodeJS.Signals | null) => void): unknown;
  kill(signal?: NodeJS.Signals | number): boolean;
}
export type SpawnProcess = (executable: string, arguments_: string[], options: { shell: false; windowsHide: true }) => ManagedChildProcess;
export type TaskEventListener = (event: TaskEvent) => void;
interface TaskManagerOptions {
  cliPath: string | (() => string | Promise<string>); taskRoot: string;
  spawn?: SpawnProcess; createSnapshot?: typeof createTaskSnapshot;
  readResults?: typeof readAppendedResults;
  /** Kept for source compatibility; live results no longer use polling. */
  pollIntervalMs?: number;
  forceKillAfterMs?: number;
  validateConfig?: (cliPath: string, configPath: string) => Promise<void>;
}
interface Run {
  child: ManagedChildProcess; taskId: string; parser: SolveEventParser;
  pending: SolutionRecord[]; batchTimer?: ReturnType<typeof setTimeout>; killTimer?: ReturnType<typeof setTimeout>;
  started: boolean; completed?: SolveSummary; cancelled: boolean; failed: boolean; closing: boolean;
  stderr: StringDecoder; diagnostic: string;
  stopFilePath: string;
  tcp: boolean;
}
const realtimePreviewLimit = 5000;
const validateWithCli = (cliPath: string, configPath: string): Promise<void> => new Promise((resolve, reject) => {
  execFile(cliPath, ['validate-config', '--config', configPath], { windowsHide: true, maxBuffer: 1024 * 1024 }, (error, _stdout, stderr) => {
    if (error) reject(new Error(stderr.trim() || error.message)); else resolve();
  });
});
const copySnapshot = (snapshot: TaskSnapshot): TaskSnapshot => ({ ...snapshot, summary: { ...snapshot.summary }, solutions: [...snapshot.solutions], events: [...snapshot.events] });
const message = (error: unknown): string => error instanceof Error ? error.message : String(error);
const fromSummary = (sum: SolveSummary): ResultSummary => ({ totalEpochs: sum.total_epochs, fixedEpochs: sum.fixed_solutions, floatEpochs: sum.float_solutions, dgnssEpochs: sum.dgnss_solutions, sppEpochs: sum.spp_solutions, invalidEpochs: sum.invalid_solutions });
const equalSummary = (a: ResultSummary, b: ResultSummary): boolean => (Object.keys(a) as Array<keyof ResultSummary>).every((key) => a[key] === b[key]);
const equalNumber = (a: number | undefined, b: number | undefined, tolerance: number) => a === undefined || b === undefined ? a === b : Math.abs(a - b) <= tolerance;
const equalRecord = (a: SolutionRecord, b: SolutionRecord): boolean => a.timestamp === b.timestamp && a.status === b.status &&
  (a.ecef === undefined || b.ecef === undefined ? a.ecef === b.ecef : a.ecef.every((v, i) => Math.abs(v - b.ecef![i]) <= 5.1e-5)) &&
  equalNumber(a.ratio, b.ratio, 1e-12 * Math.max(1, Math.abs(a.ratio ?? 0))) &&
  equalNumber(a.codeRmsM, b.codeRmsM, 5.1e-5) && equalNumber(a.phaseRmsM, b.phaseRmsM, 5.1e-7) &&
  a.fixedSystems === b.fixedSystems && a.fixReason === b.fixReason && JSON.stringify(a.reasons ?? []) === JSON.stringify(b.reasons ?? []);

export class TaskManager {
  private readonly listeners = new Set<TaskEventListener>();
  private state: TaskRuntimeState = 'idle';
  private snapshot?: TaskSnapshot;
  private run?: Run;
  constructor(private readonly options: TaskManagerOptions) {}
  subscribe(listener: TaskEventListener): () => void { this.listeners.add(listener); return () => this.listeners.delete(listener); }
  getSnapshot(): TaskSnapshot | undefined { return this.snapshot ? copySnapshot(this.snapshot) : undefined; }
  private owns(run: Run): boolean { return this.run === run && this.snapshot?.taskId === run.taskId; }

  async start(draft: TaskDraft): Promise<TaskSnapshot> {
    if (this.run || !['idle', 'completed', 'failed'].includes(this.state)) throw new Error('已有任务正在运行，不允许并发启动');
    this.state = 'validating'; this.snapshot = undefined;
    try {
      this.snapshot = await (this.options.createSnapshot ?? createTaskSnapshot)(draft, this.options.taskRoot);
      const cliPath = typeof this.options.cliPath === 'function' ? await this.options.cliPath() : this.options.cliPath;
      if (!cliPath.trim()) throw new Error('未配置 rtk_cli.exe 路径');
      const configPath = this.snapshot.configPath;
      if (!configPath) throw new Error('任务配置快照路径缺失');
      await (this.options.validateConfig ?? validateWithCli)(cliPath, configPath);
      this.transition('starting', '配置已通过原生校验，正在启动 RTK 解算');
      const stopFilePath = this.snapshot.stopFilePath;
      if (!stopFilePath) throw new Error('任务停止文件路径缺失');
      const tcp = Boolean(draft.config.input.rover.tcp || draft.config.input.base?.tcp);
      const arguments_ = ['solve', '--config', configPath, '--console-output', 'off', '--events', 'jsonl', ...(tcp ? ['--stop-file', stopFilePath] : [])];
      const child = (this.options.spawn ?? ((file, args, opts) => nodeSpawn(file, args, opts) as ManagedChildProcess))(
        cliPath, arguments_, { shell: false, windowsHide: true });
      const run: Run = { child, taskId: this.snapshot.taskId, parser: new SolveEventParser(), pending: [], started: false, cancelled: false, failed: false, closing: false, stderr: new StringDecoder('utf8'), diagnostic: '', stopFilePath, tcp };
      this.run = run;
      child.stdout.on('data', (chunk: Buffer | string) => {
        if (!this.owns(run) || run.failed || run.closing) return;
        try { this.consume(run, run.parser.push(Buffer.isBuffer(chunk) ? chunk : Buffer.from(chunk))); }
        catch (error) {
          if (error instanceof SolveProtocolError) this.consume(run, error.events);
          this.fail(run, message(error));
        }
      });
      child.stderr.on('data', (chunk: Buffer | string) => { if (this.owns(run) && !run.closing) this.diagnostics(run, run.stderr.write(Buffer.isBuffer(chunk) ? chunk : Buffer.from(chunk))); });
      child.on('error', (error) => { if (this.owns(run)) this.fail(run, `RTK 进程错误：${error.message}`); });
      child.on('close', (code, signal) => { void this.close(run, code, signal); });
      this.transition('running', 'RTK 解算已启动');
      return copySnapshot(this.snapshot);
    } catch (error) {
      this.state = 'failed';
      if (this.snapshot) { this.snapshot.error = message(error); this.transition('failed', `启动失败：${message(error)}`, 'error'); }
      throw error;
    }
  }
  async stop(): Promise<TaskSnapshot | undefined> {
    const run = this.run;
    if (run && this.owns(run) && !run.closing && ['starting', 'running'].includes(this.state)) {
      run.cancelled = true; this.transition('stopping', '正在请求 RTK 解算优雅停止');
      if (run.tcp) {
        try { await writeFile(run.stopFilePath, 'stop\n', { encoding: 'utf8', flag: 'wx' }); }
        catch (error) {
          if ((error as NodeJS.ErrnoException).code !== 'EEXIST') {
            this.fail(run, `无法创建停止请求文件：${message(error)}`);
            return this.getSnapshot();
          }
        }
      }
      else run.child.kill();
      if (!this.owns(run) || run.closing) return this.getSnapshot();
      run.killTimer = setTimeout(() => { if (this.owns(run) && !run.closing) run.child.kill('SIGKILL'); }, this.options.forceKillAfterMs ?? 10_000);
      run.killTimer.unref();
    }
    return this.getSnapshot();
  }
  private transition(state: TaskRuntimeState, text: string, type: TaskEvent['type'] = 'state'): void {
    this.state = state; if (this.snapshot) this.snapshot.state = state; this.emit(type, text, { state });
  }
  private emit(type: TaskEvent['type'], text: string, details: Partial<TaskEvent> = {}): void {
    if (!this.snapshot) return;
    const event: TaskEvent = { taskId: this.snapshot.taskId, timestamp: new Date().toISOString(), type, message: text, inputMode: this.snapshot.inputMode, ...details };
    const { records: _records, finalRecords: _finalRecords, ...light } = event;
    this.snapshot.events.push(light);
    if (this.snapshot.events.length > 2000) {
      this.snapshot.events.splice(0, this.snapshot.events.length - 2000);
      this.snapshot.events[0] = { taskId: event.taskId, timestamp: event.timestamp, type: 'log', message: '日志历史已截断，仅保留最近 2,000 条' };
    }
    for (const listener of this.listeners) listener(event);
  }
  private diagnostics(run: Run, text: string, final = false): void {
    run.diagnostic += text;
    let end: number;
    while ((end = run.diagnostic.indexOf('\n')) >= 0) {
      const line = run.diagnostic.slice(0, end).replace(/\r$/, ''); run.diagnostic = run.diagnostic.slice(end + 1);
      if (line) this.emit('log', line.slice(0, 8192));
    }
    if (run.diagnostic.length > 8192) { this.emit('log', `${run.diagnostic.slice(0, 8192)}（长日志截断）`); run.diagnostic = ''; }
    if (final && run.diagnostic) { this.emit('log', run.diagnostic); run.diagnostic = ''; }
  }
  private consume(run: Run, events: SolveEvent[]): void {
    for (const event of events) {
      if (!this.owns(run) || run.failed) break;
      if (event.type === 'started') {
        run.started = true; this.snapshot!.startedAt = new Date().toISOString();
        this.emit('state', '已连接解算事件流', { state: this.state, startedAt: this.snapshot!.startedAt });
      } else if (event.type === 'phase') {
        this.snapshot!.phase = event.phase;
        this.emit('state', `解算阶段：${event.phase}`, { state: this.state, phase: event.phase });
      } else if (event.type === 'solution') {
        const parsed = parseSolutionRecord(event.solution, event.seq, this.snapshot!.baseStation);
        if (!parsed.record) { this.fail(run, parsed.event?.message ?? '解算数据无效'); break; }
        parsed.record.epoch = event.seq; this.applyRecords(run, [parsed.record]);
      } else if (event.type === 'transport') {
        const current = { ...(this.snapshot!.transport ?? {}), [event.station]: event };
        this.snapshot!.transport = current;
        this.emit('log', `${event.station === 'base' ? '基站' : '流动站'} TCP ${event.state}（${event.bytes_received} 字节）`, { transport: event });
      } else if (event.type === 'completed') run.completed = event.summary;
      else this.fail(run, `解算失败：${event.message}`);
    }
  }
  private applyRecords(run: Run, records: SolutionRecord[]): void {
    const snapshot = this.snapshot!;
    const first = snapshot.solutions.length === 0;
    for (const record of records) {
      snapshot.solutions.push(record); snapshot.summary.totalEpochs += 1;
      const key = ({ fixed: 'fixedEpochs', float: 'floatEpochs', dgnss: 'dgnssEpochs', spp: 'sppEpochs', invalid: 'invalidEpochs' } as const)[record.status];
      snapshot.summary[key] += 1; run.pending.push(record);
    }
    if (run.tcp && snapshot.solutions.length > realtimePreviewLimit) snapshot.solutions.splice(0, snapshot.solutions.length - realtimePreviewLimit);
    snapshot.lastSolutionReceivedAt = new Date().toISOString();
    if (first) this.flush(run);
    else if (!run.batchTimer) {
      run.batchTimer = setTimeout(() => { if (this.owns(run)) this.flush(run); }, 100); run.batchTimer.unref();
    }
  }
  private flush(run: Run): void {
    if (run.batchTimer) clearTimeout(run.batchTimer); run.batchTimer = undefined;
    if (!this.owns(run) || !run.pending.length) return;
    const records = run.pending; run.pending = [];
    this.emit('progress', `新增 ${records.length} 条解算结果`, { records, summary: { ...this.snapshot!.summary }, lastSolutionReceivedAt: this.snapshot!.lastSolutionReceivedAt });
  }
  private kill(run: Run): void {
    if (run.killTimer || run.closing) return;
    run.child.kill();
    if (!this.owns(run) || run.closing) return;
    run.killTimer = setTimeout(() => { if (this.owns(run) && !run.closing) run.child.kill('SIGKILL'); }, this.options.forceKillAfterMs ?? 5000);
    run.killTimer.unref();
  }
  private fail(run: Run, text: string): void {
    if (!this.owns(run) || run.failed) return;
    run.failed = true; this.flush(run); this.snapshot!.error = text;
    this.transition('failed', `${text}；未完成的实时预览，正式结果可能未提交`, 'error');
    this.kill(run);
  }
  private async close(run: Run, code: number | null, signal: NodeJS.Signals | null): Promise<void> {
    if (!this.owns(run) || run.closing) return;
    run.closing = true;
    if (run.killTimer) clearTimeout(run.killTimer); run.killTimer = undefined;
    try {
      this.diagnostics(run, run.stderr.end(), true);
      try { this.consume(run, run.parser.finish()); } catch (error) { this.fail(run, message(error)); }
      this.flush(run);
      if (run.failed) return;
      if (run.cancelled && !run.tcp) throw new Error('任务已取消');
      if (run.cancelled && (!run.completed || !['stop_requested', 'duration_elapsed'].includes(String(run.completed.termination)))) throw new Error('任务已停止，但 CLI 未提交有效的正式终止结果');
      if (code !== 0) {
        const reason = signal ? `信号 ${signal}` : `退出码 ${String(code)}`;
        throw new Error(run.started ? reason : `${reason}；未收到协议握手，CLI 版本不兼容或启动失败，请检查打包 CLI 和诊断日志`);
      }
      if (!run.started) throw new Error('未收到协议握手，CLI 版本不兼容；请同步更新打包 CLI');
      if (!run.completed) throw new Error('未收到唯一 completed 事件');
      const snapshot = this.snapshot!;
      if (!equalSummary(snapshot.summary, fromSummary(run.completed))) throw new Error('实时统计与 completed.summary 不一致');
      if (!snapshot.outputPath) throw new Error('正式结果路径缺失');
      let records: SolutionRecord[], summary: ResultSummary;
      if (this.options.readResults) {
        const delta = await this.options.readResults(snapshot.outputPath, initialCursor(snapshot.outputPath.endsWith('.csv') ? 'csv' : 'jsonl'), snapshot.baseStation);
        if (delta.events.length) throw new Error(delta.events.map((e) => e.message).join('；'));
        records = delta.records;
        summary = createEmptySummary();
        for (const r of records) { summary.totalEpochs += 1; summary[({ fixed: 'fixedEpochs', float: 'floatEpochs', dgnss: 'dgnssEpochs', spp: 'sppEpochs', invalid: 'invalidEpochs' } as const)[r.status]] += 1; }
      } else ({ records, summary } = await readResultFile(snapshot.outputPath, snapshot.baseStation));
      if (!this.owns(run)) return;
      const offset = records.length - snapshot.solutions.length;
      if (!equalSummary(snapshot.summary, summary) || offset < 0 || !snapshot.solutions.every((record, i) => equalRecord(record, records[offset + i]))) throw new Error('实时记录与正式文件对账失败');
      snapshot.solutions = records;
      snapshot.termination = run.completed.termination;
      snapshot.transportSummary = run.completed.transport;
      this.transition('completed', run.cancelled ? '已主动停止；正式文件与实时记录对账一致，结果已保留' : 'RTK 解算已完成，正式文件与实时记录对账一致');
      this.emit('state', '已读取并核对正式结果', { state: 'completed', finalRecords: records, summary: { ...summary }, termination: run.completed.termination });
    } catch (error) { this.fail(run, message(error)); }
    finally {
      if (run.batchTimer) clearTimeout(run.batchTimer);
      if (run.killTimer) clearTimeout(run.killTimer);
      if (this.owns(run)) this.run = undefined;
    }
  }
}
