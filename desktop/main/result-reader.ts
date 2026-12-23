import { open, stat } from 'node:fs/promises';
import {
  createEmptySummary,
  type OutputFormat,
  type ReadDelta,
  type ResultCursor,
  type ResultSummary,
  type SolutionRecord,
  type TaskEvent,
} from '../shared/contracts';
import { ecefToEnu, type BaseStationForm, type Vector3 } from '../shared/solver-config';

type JsonObject = Record<string, unknown>;
type ResultStatus = SolutionRecord['status'];

const isJsonObject = (value: unknown): value is JsonObject =>
  typeof value === 'object' && value !== null && !Array.isArray(value);

const isFiniteNumber = (value: unknown): value is number =>
  typeof value === 'number' ? Number.isFinite(value) :
    typeof value === 'string' && value.trim() !== '' && Number.isFinite(Number(value));

const toNumber = (value: unknown): number | undefined =>
  isFiniteNumber(value) ? Number(value) : undefined;

const normalizeStatus = (value: unknown): ResultStatus | undefined => {
  if (typeof value !== 'string') return undefined;
  const status = value.toLowerCase();
  return ['fixed', 'float', 'dgnss', 'spp', 'invalid'].includes(status) ? status as ResultStatus : undefined;
};

const makeEvent = (line: number, message: string): TaskEvent => ({
  taskId: 'result-reader',
  timestamp: new Date().toISOString(),
  type: 'error',
  message: `第 ${line} 行结果无效：${message}`,
});

const requiredTime = (source: JsonObject): string | undefined => {
  const seconds = source.time_gpst_s ?? (isJsonObject(source.time) ? source.time.seconds : undefined);
  const nanoseconds = source.time_gpst_ns ?? (isJsonObject(source.time) ? source.time.nanoseconds : undefined);
  const secondsNumber = toNumber(seconds);
  if (secondsNumber === undefined || !Number.isSafeInteger(secondsNumber)) return undefined;
  const nanosecondsNumber = nanoseconds === undefined || nanoseconds === null ? 0 : toNumber(nanoseconds);
  if (nanosecondsNumber === undefined || !Number.isInteger(nanosecondsNumber) || nanosecondsNumber < 0 || nanosecondsNumber >= 1e9) return undefined;
  if (nanosecondsNumber === 0) return String(secondsNumber);
  return `${secondsNumber}.${Math.abs(Math.trunc(nanosecondsNumber)).toString().padStart(9, '0')}`;
};

const optionalNumber = (source: JsonObject, key: string): number | undefined => toNumber(source[key]);

export const parseSolutionRecord = (source: JsonObject, line: number, baseStation?: BaseStationForm | null): { record?: SolutionRecord; event?: TaskEvent } => {
  const status = normalizeStatus(source.status);
  if (!status) return { event: makeEvent(line, 'status 必须是 Fixed、Float、DGNSS、SPP 或 Invalid') };

  const timestamp = requiredTime(source);
  if (!timestamp) return { event: makeEvent(line, '缺少或损坏的时间字段') };

  const absent = (value: unknown) => value == null || value === '';
  if (source.position_ecef_m != null && (!Array.isArray(source.position_ecef_m) || source.position_ecef_m.length !== 3)) return { event: makeEvent(line, 'ECEF 数组长度必须为 3') };
  const position = Array.isArray(source.position_ecef_m) ? source.position_ecef_m : undefined;
  const x = source.x_m ?? position?.[0], y = source.y_m ?? position?.[1], z = source.z_m ?? position?.[2];
  const coordinatesProvided = !absent(x) || !absent(y) || !absent(z) || position !== undefined;
  const latitude = toNumber(x), longitude = toNumber(y), height = toNumber(z);
  if (coordinatesProvided && (latitude === undefined || longitude === undefined || height === undefined)) return { event: makeEvent(line, '三个坐标必须同时存在且为有限数值') };

  const fit = isJsonObject(source.fit) ? source.fit : source;
  const refSat = source.ref_sat ?? source.reference_satellite;
  const ratio = optionalNumber(source, 'ratio');
  const nis = optionalNumber(source, 'nis');
  const phaseRmsM = optionalNumber(fit, 'phase_rms_m');
  const codeRmsM = optionalNumber(fit, 'code_rms_m');
  const ambiguities = optionalNumber(source, 'ambiguities') ?? optionalNumber(source, 'ambiguity_count');
  // Infer only from the accepted integer identities, never from the requested systems.
  const ids = source.fixed_ambiguity_identities;
  const identities = Array.isArray(ids) ? ids.join(';') : typeof ids === 'string' ? ids : '';
  const fixedSystems = status === 'fixed'
    ? ['G', 'C', 'E'].filter(id => identities.includes(`constellation=${id}|`)).join(' + ') : '';
  const record: SolutionRecord = {
    ...(fixedSystems ? { fixedSystems } : {}),
    timestamp,
    status,
    ...(typeof source.fix_reason === 'string' && source.fix_reason ? { fixReason: source.fix_reason } : {}),
    ...(Array.isArray(source.reasons) ? { reasons: source.reasons.filter((v): v is string => typeof v === 'string') } : typeof source.reasons === 'string' ? { reasons: source.reasons.split(';').filter(Boolean) } : {}),
    ...(latitude === undefined ? {} : { latitude, longitude, height }),
    ...(ratio === undefined ? {} : { ratio }),
    ...(nis === undefined ? {} : { nis }),
    ...(phaseRmsM === undefined ? {} : { phaseRmsM }),
    ...(codeRmsM === undefined ? {} : { codeRmsM }),
    ...(typeof refSat !== 'string' || refSat.trim() === '' ? {} : { refSat }),
    ...(ambiguities === undefined ? {} : { ambiguities }),
    ...(latitude === undefined ? {} : {
      ecef: [latitude, longitude!, height!] as Vector3,
      ...(baseStation ? { enu: ecefToEnu([latitude, longitude!, height!], baseStation) } : {}),
    }),
  };
  return { record };
};

const csvRecordEnd = (text: string): number => {
  let quoted = false;
  let end = 0;
  for (let index = 0; index < text.length; index += 1) {
    if (text[index] === '"') {
      if (quoted && text[index + 1] === '"') index += 1;
      else quoted = !quoted;
    } else if (text[index] === '\n' && !quoted) {
      end = index + 1;
    }
  }
  return end;
};

const parseCsvFields = (record: string): string[] => {
  const fields: string[] = [];
  let value = '';
  let quoted = false;
  let closedQuote = false;
  for (let index = 0; index < record.length; index += 1) {
    const char = record[index];
    if (quoted) {
      if (char === '"' && record[index + 1] === '"') {
        value += '"';
        index += 1;
      } else if (char === '"') {
        quoted = false;
        closedQuote = true;
      } else {
        value += char;
      }
    } else if (char === ',') {
      fields.push(value);
      value = '';
      closedQuote = false;
    } else if (char === '"' && value === '' && !closedQuote) {
      quoted = true;
    } else if (closedQuote || char === '"') {
      throw new Error('Malformed CSV quoting');
    } else {
      value += char;
    }
  }
  if (quoted) throw new Error('Unterminated CSV field');
  fields.push(value);
  return fields;
};

const parseCsvLine = (header: string[], line: string): JsonObject => {
  const values = parseCsvFields(line);
  if (values.length !== header.length) throw new Error('CSV column count mismatch');
  return Object.fromEntries(header.map((name, index) => [name, values[index]]));
};

export const initialCursor = (format: OutputFormat): ResultCursor => ({ format, byteOffset: 0, line: 0 });

export const readAppendedResults = async (filePath: string, cursor: ResultCursor, baseStation?: BaseStationForm | null): Promise<ReadDelta> => {
  let metadata;
  try { metadata = await stat(filePath); }
  catch (error: any) {
    if (error?.code === 'ENOENT') return { records: [], events: [], cursor };
    throw error;
  }
  const activeCursor = cursor.byteOffset > metadata.size ? initialCursor(cursor.format) : cursor;
  const bytesToRead = metadata.size - activeCursor.byteOffset;
  const handle = await open(filePath, 'r');
  const buffer = Buffer.alloc(bytesToRead);
  try {
    if (bytesToRead > 0) await handle.read(buffer, 0, bytesToRead, activeCursor.byteOffset);
  } finally {
    await handle.close();
  }

  const appended = buffer.toString('utf8');
  const completeEnd = activeCursor.format === 'csv' ? csvRecordEnd(appended) : appended.lastIndexOf('\n') + 1;
  if (completeEnd === 0) return { records: [], events: [], cursor: activeCursor };
  const completeText = appended.slice(0, completeEnd);
  const records: SolutionRecord[] = [];
  const events: TaskEvent[] = [];
  let header = activeCursor.header;
  let lineNumber = activeCursor.line;

  const rows: Array<{ text: string; line: number }> = [];
  if (activeCursor.format === 'csv') {
    let quoted = false;
    let start = 0;
    let rowLine = lineNumber + 1;
    for (let index = 0; index < completeText.length; index += 1) {
      if (completeText[index] === '"') {
        if (quoted && completeText[index + 1] === '"') index += 1;
        else quoted = !quoted;
      } else if (completeText[index] === '\n') {
        lineNumber += 1;
        if (!quoted) {
          const raw = completeText.slice(start, index);
          rows.push({ text: raw.endsWith('\r') ? raw.slice(0, -1) : raw, line: rowLine });
          start = index + 1;
          rowLine = lineNumber + 1;
        }
      }
    }
  } else {
    for (const raw of completeText.slice(0, -1).split('\n')) {
      lineNumber += 1;
      rows.push({ text: raw.endsWith('\r') ? raw.slice(0, -1) : raw, line: lineNumber });
    }
  }

  for (const row of rows) {
    const line = row.text;
    if (line.trim() === '') continue;
    if (activeCursor.format === 'csv' && !header) {
      header = parseCsvFields(line).map((name) => name.trim());
      continue;
    }
    try {
      const source = activeCursor.format === 'csv'
        ? parseCsvLine(header ?? [], line)
        : JSON.parse(line) as unknown;
      if (!isJsonObject(source)) {
        events.push(makeEvent(row.line, 'JSONL 记录必须是对象'));
        continue;
      }
      const parsed = parseSolutionRecord(source, row.line, baseStation);
      if (parsed.record) records.push(parsed.record);
      if (parsed.event) events.push(parsed.event);
    } catch {
      events.push(makeEvent(row.line, activeCursor.format === 'csv' ? 'CSV 记录无法解析' : 'JSONL 记录不是有效 JSON'));
    }
  }

  return {
    records,
    events,
    cursor: {
      format: activeCursor.format,
      byteOffset: activeCursor.byteOffset + Buffer.byteLength(completeText),
      line: lineNumber,
      ...(header ? { header } : {}),
    },
  };
};

export const readResultFile = async (filePath: string, baseStation?: BaseStationForm | null): Promise<{ records: SolutionRecord[]; summary: ResultSummary }> => {
  const format: OutputFormat = filePath.toLowerCase().endsWith('.csv') ? 'csv' : 'jsonl';
  const delta = await readAppendedResults(filePath, initialCursor(format), baseStation);
  if (delta.events.length) throw new Error(delta.events.map((event) => event.message).join('；'));
  const metadata = await stat(filePath);
  const records = [...delta.records];
  if (delta.cursor.byteOffset < metadata.size) {
    const handle = await open(filePath, 'r');
    const buffer = Buffer.alloc(metadata.size - delta.cursor.byteOffset);
    try { await handle.read(buffer, 0, buffer.length, delta.cursor.byteOffset); }
    finally { await handle.close(); }
    const tail = buffer.toString('utf8').trim();
    if (tail) {
      try {
        const source = format === 'csv' ? parseCsvLine(delta.cursor.header ?? [], tail) : JSON.parse(tail) as unknown;
        if (!isJsonObject(source)) throw new Error('末尾记录不是对象');
        const parsed = parseSolutionRecord(source, delta.cursor.line + 1, baseStation);
        if (!parsed.record) throw new Error(parsed.event?.message ?? '末尾记录无效');
        records.push(parsed.record);
      } catch (error: any) { throw new Error(`结果文件末尾包含未完成的记录：${error?.message ?? error}`); }
    }
  }
  return { records, summary: summarizeRecords(records) };
};

export const summarizeRecords = (records: ReadonlyArray<Pick<SolutionRecord, 'status'>>): ResultSummary => {
  const summary = createEmptySummary();
  for (const record of records) {
    summary.totalEpochs += 1;
    if (record.status === 'fixed') summary.fixedEpochs += 1;
    else if (record.status === 'float') summary.floatEpochs += 1;
    else if (record.status === 'dgnss') summary.dgnssEpochs += 1;
    else if (record.status === 'spp') summary.sppEpochs += 1;
    else summary.invalidEpochs += 1;
  }
  return summary;
};
