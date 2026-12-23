import { StringDecoder } from 'node:string_decoder';
import type { SolveEvent } from '../shared/contracts';
import { parseSolutionRecord } from './result-reader';

const object = (value: unknown): value is Record<string, unknown> => typeof value === 'object' && value !== null && !Array.isArray(value);
const count = (value: unknown): value is number => Number.isSafeInteger(value) && Number(value) >= 0;
export class SolveProtocolError extends Error {
  constructor(message: string, readonly events: SolveEvent[] = []) { super(message); }
}

/// 缓冲只限于当前行；即使一块包含有效帧和坏帧，错误也携带已解析的有效帧。
export class SolveEventParser {
  private readonly decoder = new StringDecoder('utf8');
  private parts: string[] = [];
  private bytes = 0;
  private seq = 0;
  private started = false;
  private completed = false;
  private failed = false;
  private finished = false;

  push(chunk: Buffer): SolveEvent[] {
    if (this.failed || this.finished) return [];
    const events: SolveEvent[] = [];
    try {
      let start = 0;
      while (start < chunk.length) {
        const newline = chunk.indexOf(10, start);
        const end = newline < 0 ? chunk.length : newline;
        this.bytes += end - start;
        if (this.bytes > 1024 * 1024) throw new Error('事件行超过 1 MiB');
        this.parts.push(this.decoder.write(chunk.subarray(start, end)));
        if (newline < 0) break;
        let line = this.parts.join('');
        this.parts = []; this.bytes = 0;
        if (line.endsWith('\r')) line = line.slice(0, -1);
        events.push(this.parse(line));
        start = end + 1;
      }
      return events;
    } catch (error) {
      this.failed = true; this.parts = []; this.bytes = 0;
      throw new SolveProtocolError(`解算事件协议失败：${error instanceof Error ? error.message : String(error)}`, events);
    }
  }
  finish(): SolveEvent[] {
    if (this.failed || this.finished) return [];
    this.finished = true;
    this.parts.push(this.decoder.end());
    if (this.bytes || this.parts.join('').length) throw new SolveProtocolError('解算事件尾记录截断（缺少换行）');
    return [];
  }
  private parse(line: string): SolveEvent {
    const source: unknown = JSON.parse(line);
    if (!object(source) || source.schema !== 'rtk.solve.events' || source.version !== 1) throw new Error('schema/version 不兼容');
    if (this.completed) throw new Error('completed 重复或结束后仍有事件');
    if (!this.started && source.type !== 'started' && source.type !== 'error') throw new Error('缺少 started 握手，CLI 版本不兼容');
    switch (source.type) {
      case 'started':
        if (this.started || typeof source.config_digest !== 'string' || !object(source.runtime_output) ||
          typeof source.runtime_output.console_output !== 'boolean' || source.runtime_output.events !== 'jsonl') throw new Error('started 载荷无效/重复');
        this.started = true; break;
      case 'phase':
        if (!['loading_navigation', 'solving', 'finalizing'].includes(String(source.phase))) throw new Error('phase 无效');
        break;
      case 'solution': {
        if (!count(source.seq) || source.seq !== this.seq + 1) throw new Error('solution.seq 必须从 1 连续递增');
        const sol = source.solution;
        if (!object(sol) || !object(sol.time) || !Number.isSafeInteger(sol.time.seconds) ||
          !count(sol.time.nanoseconds) || sol.time.nanoseconds >= 1e9 ||
          !['fixed', 'float', 'dgnss', 'spp', 'invalid'].includes(String(sol.status))) throw new Error('solution/time/status 载荷无效');
        if (sol.position_ecef_m != null && (!Array.isArray(sol.position_ecef_m) || sol.position_ecef_m.length !== 3 ||
          !sol.position_ecef_m.every((v) => typeof v === 'number' && Number.isFinite(v)))) throw new Error('position_ecef_m 必须为三个有限数值或 null');
        if (sol.fit != null && !object(sol.fit)) throw new Error('fit 无效');
        for (const [obj, keys] of [[sol, ['ratio', 'nis']], [sol.fit ?? {}, ['code_rms_m', 'phase_rms_m']]] as const) {
          for (const key of keys) {
            const value = (obj as Record<string, unknown>)[key];
            if (value != null && (typeof value !== 'number' || !Number.isFinite(value))) throw new Error(`${key} 必须为有限数值或 null`);
          }
        }
        if (sol.fix_reason != null && typeof sol.fix_reason !== 'string') throw new Error('fix_reason 无效');
        if (sol.reasons != null && (!Array.isArray(sol.reasons) || !sol.reasons.every((v) => typeof v === 'string'))) throw new Error('reasons 无效');
        const parsed = parseSolutionRecord(sol, source.seq);
        if (!parsed.record) throw new Error(parsed.event?.message ?? 'solution 无效');
        this.seq = source.seq; break;
      }
      case 'transport':
        if (!['base', 'rover'].includes(String(source.station)) || !['connecting', 'connected', 'retrying', 'receiving', 'stopped'].includes(String(source.state)) ||
          !count(source.generation) || !count(source.bytes_received) || !count(source.reconnects) || !count(source.diagnostics)) throw new Error('transport 载荷无效');
        if (source.host != null && typeof source.host !== 'string') throw new Error('transport.host 无效');
        if (source.port != null && (!count(source.port) || source.port < 1 || source.port > 65535)) throw new Error('transport.port 无效');
        for (const key of ['observation_epochs', 'ephemerides'] as const) if (source[key] != null && !count(source[key])) throw new Error(`transport.${key} 无效`);
        break;
      case 'completed': {
        const sum = source.summary;
        const keys = ['fixed_solutions', 'float_solutions', 'dgnss_solutions', 'spp_solutions', 'invalid_solutions'];
        if (!object(sum) || sum.status !== 'completed' || (sum.termination != null && !['stop_requested', 'duration_elapsed'].includes(String(sum.termination))) || !count(sum.total_epochs) || !keys.every((k) => count(sum[k])) ||
          keys.reduce((n, k) => n + Number(sum[k]), 0) !== sum.total_epochs) throw new Error('completed.summary 计数无效');
        this.completed = true; break;
      }
      case 'error':
        if (typeof source.message !== 'string' || !source.message.trim()) throw new Error('error.message 无效');
        break;
      default: throw new Error('未知事件类型');
    }
    return source as SolveEvent;
  }
}
