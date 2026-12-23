import { access, mkdir, readFile, stat, writeFile } from 'node:fs/promises';
import path from 'node:path';
import { randomUUID } from 'node:crypto';
import { createEmptySummary, type TaskDraft, type TaskSnapshot, type ValidationResult } from '../shared/contracts';
import { serializeSolverConfig, validateSolverConfigForm } from '../shared/solver-config';

const validateFile = async (filePath: string): Promise<string | undefined> => {
  if (!filePath.trim()) return '必填';
  try { return (await stat(path.resolve(filePath))).isFile() ? undefined : '必须是文件'; }
  catch { return '不存在'; }
};
const validateStationFile = async (station: TaskDraft['config']['input']['rover']): Promise<string | undefined> => station.tcp ? undefined : validateFile(station.path);

const validateDirectory = async (directory: string): Promise<string | undefined> => {
  if (!directory.trim()) return '必填';
  try { return (await stat(path.resolve(directory))).isDirectory() ? undefined : '必须是目录'; }
  catch { return '不存在'; }
};

export const validateDraft = async (draft: TaskDraft): Promise<ValidationResult> => {
  const errors: Record<string, string> = Object.fromEntries(
    Object.entries(validateSolverConfigForm(draft.config)).map(([key, value]) => [`config.${key}`, value]),
  );
  const checks: Array<Promise<void>> = [];
  const checkFile = (key: string, value: string) => checks.push(validateFile(value).then((message) => { if (message) errors[key] = message; }));
  checks.push(validateStationFile(draft.config.input.rover).then((message) => { if (message) errors['config.input.rover.path'] = message; }));
  if (draft.config.input.base && !draft.config.input.base.tcp && draft.config.input.base.path.trim()) checkFile('config.input.base.path', draft.config.input.base.path);
  draft.config.input.navigation.forEach((file, index) => checkFile(`config.input.navigation.${index}`, file));
  if (draft.config.input.bds_orbit_catalog.trim()) checkFile('config.input.bds_orbit_catalog', draft.config.input.bds_orbit_catalog);
  checks.push(validateDirectory(draft.outputParentPath).then((message) => { if (message) errors.outputParentPath = message; }));
  await Promise.all(checks);
  return { valid: Object.keys(errors).length === 0, errors };
};

const absoluteStation = (station: Record<string, unknown>): Record<string, unknown> => typeof station.tcp === 'object' && station.tcp !== null
  ? station
  : { ...station, path: path.resolve(String(station.path)) };

const taskOutput = (directory: string, name: string): string => path.join(directory, name);

export const createTaskSnapshot = async (draft: TaskDraft, _taskRoot: string): Promise<TaskSnapshot> => {
  const validation = await validateDraft(draft);
  if (!validation.valid) throw new Error(`配置无效：${Object.entries(validation.errors).map(([field, message]) => `${field}: ${message}`).join('；')}`);

  const taskId = randomUUID();
  const taskDirectory = path.resolve(draft.outputParentPath, `rtk-task-${taskId}`);
  const configPath = path.join(taskDirectory, 'config.json');
  const extension = draft.config.output.format;
  const outputPath = taskOutput(taskDirectory, `solution.${extension}`);
  const stopFilePath = taskOutput(taskDirectory, 'stop.request');
  const document = serializeSolverConfig(draft.config) as Record<string, any>;
  document.input = { ...document.input, rover: absoluteStation(document.input.rover), ...(document.input.base ? { base: absoluteStation(document.input.base) } : {}), ...(document.input.navigation?.length ? { navigation: document.input.navigation.map((item: string) => path.resolve(item)) } : {}) };
  if (document.input.bds_orbit_catalog) document.input.bds_orbit_catalog = path.resolve(document.input.bds_orbit_catalog);
  document.output = { ...document.output, solution_file: outputPath, summary_file: taskOutput(taskDirectory, 'solution-summary.json'), overwrite: true };
  const preparation = { ...(document.output.preparation ?? {}) };
  if (preparation.enabled) {
    preparation.base_observations_file = taskOutput(taskDirectory, 'base-observations.jsonl');
    preparation.rover_observations_file = taskOutput(taskDirectory, 'rover-observations.jsonl');
    preparation.prepared_epochs_file = taskOutput(taskDirectory, 'prepared-epochs.jsonl');
    preparation.summary_file = taskOutput(taskDirectory, 'preparation-summary.json');
    preparation.overwrite = true;
  }
  document.output.preparation = preparation;
  await mkdir(taskDirectory, { recursive: false });
  await writeFile(configPath, `${JSON.stringify(document, null, 2)}\n`, { encoding: 'utf8', flag: 'wx' });
  await access(configPath);
  return { taskId, state: 'idle', summary: createEmptySummary(), solutions: [], events: [], configPath, outputPath, stopFilePath, inputMode: draft.config.input.rover.tcp || draft.config.input.base?.tcp ? 'tcp' : 'file', baseStation: draft.config.base_station };
};

// Resolve input references before the task moves into its own output directory.
export const loadTaskConfig = async (file: string): Promise<string> => {
  const text = await readFile(file, 'utf8');
  const document = JSON.parse(text.replace(/^\uFEFF/, ''));
  const input = document?.input;
  if (!input) return text;
  const absolute = (value: unknown) => typeof value === 'string' && value.trim()
    ? path.resolve(path.dirname(file), value) : value;
  for (const key of ['base', 'rover']) {
    if (typeof input[key] === 'string') input[key] = absolute(input[key]);
    else if (input[key]?.path) input[key].path = absolute(input[key].path);
  }
  if (Array.isArray(input.navigation)) input.navigation = input.navigation.map(absolute);
  if (input.bds_orbit_catalog) input.bds_orbit_catalog = absolute(input.bds_orbit_catalog);
  return JSON.stringify(document);
};
