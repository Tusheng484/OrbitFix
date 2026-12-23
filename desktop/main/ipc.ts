import { mkdir, readFile, writeFile } from 'node:fs/promises';
import path from 'node:path';
import type { OpenDialogOptions, SaveDialogOptions } from 'electron';
import { z } from 'zod';
import type {
  DesktopSettings,
  FilePickerKind,
  TaskDraft,
  TaskEvent,
  TaskSnapshot,
} from '../shared/contracts';
import { loadTaskConfig } from './config';
import { parseSolverConfig } from '../shared/solver-config';
import { readResultFile } from './result-reader';

type IpcHandler = (event: unknown, value?: unknown) => unknown;

export interface IpcMainLike {
  handle(channel: string, handler: IpcHandler): void;
}

interface DialogLike {
  showOpenDialog(options: OpenDialogOptions): Promise<{ canceled: boolean; filePaths: string[] }>;
  showSaveDialog(options: SaveDialogOptions): Promise<{ canceled: boolean; filePath?: string }>;
}

interface TaskManagerLike {
  start(draft: TaskDraft): Promise<TaskSnapshot>;
  stop(): Promise<TaskSnapshot | undefined>;
  subscribe(listener: (event: TaskEvent) => void): () => void;
}

interface RegisterIpcOptions {
  ipcMain: IpcMainLike;
  dialog: DialogLike;
  taskManager: TaskManagerLike;
  settingsPath: string;
  publishTaskEvent(event: TaskEvent): void;
}

const requiredPath = z.string().trim().min(1).max(32_767);
const optionalPath = z.string().trim().max(32_767).optional();
const taskDraftSchema = z.object({
  config: z.unknown(),
  outputParentPath: requiredPath,
}).strict();
const filePickerKindSchema = z.enum(['config', 'observation', 'orbit', 'executable', 'result', 'navigation']).optional();
const settingsSchema = z.object({
  theme: z.enum(['system', 'light', 'dark']),
  cliPath: z.string().max(32_767).refine(
    (value) => value === '' || path.basename(value.replaceAll('\\', '/')).toLowerCase() === 'rtk_cli.exe',
  ),
  defaultOutputDirectory: z.string().max(32_767),
  refreshIntervalMs: z.number().int().min(100).max(10_000),
}).strict();
const configTextSchema = z.string().max(5 * 1024 * 1024);

export const defaultSettings: DesktopSettings = {
  theme: 'system',
  cliPath: '',
  defaultOutputDirectory: '',
  refreshIntervalMs: 500,
};

const parseRequest = <T>(schema: z.ZodType<T>, value: unknown): T => {
  const parsed = schema.safeParse(value);
  if (!parsed.success) throw new Error('请求包含不允许的字段或格式');
  return parsed.data;
};

const pickerOptions: Record<FilePickerKind, OpenDialogOptions> = {
  config: { properties: ['openFile'], filters: [{ name: 'JSON 配置', extensions: ['json'] }] },
  observation: { properties: ['openFile'], filters: [{ name: '观测文件', extensions: ['obs', 'rnx', 'o', 'log'] }] },
  orbit: { properties: ['openFile'], filters: [{ name: '轨道分类目录', extensions: ['txt', 'json'] }] },
  navigation: { properties: ['openFile'], filters: [{ name: '星历/导航文件', extensions: ['nav', 'rnx', '24p', '24n', 'p', 'n', 'oem', 'log'] }] },
  executable: { properties: ['openFile'], filters: [{ name: 'RTK CLI', extensions: ['exe'] }] },
  result: { properties: ['openFile'], filters: [{ name: '定位结果', extensions: ['csv', 'jsonl'] }] },
};

export const readSettings = async (settingsPath: string): Promise<DesktopSettings> => {
  try {
    const source: unknown = JSON.parse(await readFile(settingsPath, 'utf8'));
    return settingsSchema.parse(source);
  } catch (error) {
    if ((error as NodeJS.ErrnoException).code === 'ENOENT') return { ...defaultSettings };
    throw new Error(`设置文件无效：${error instanceof Error ? error.message : String(error)}`);
  }
};

const writeSettings = async (settingsPath: string, settings: DesktopSettings): Promise<DesktopSettings> => {
  await mkdir(path.dirname(settingsPath), { recursive: true });
  await writeFile(settingsPath, `${JSON.stringify(settings, null, 2)}\n`, 'utf8');
  return settings;
};

export const registerIpcHandlers = (options: RegisterIpcOptions): (() => void) => {
  const { ipcMain, dialog, taskManager, settingsPath, publishTaskEvent } = options;

  ipcMain.handle('dialog:pick-file', async (_event, value) => {
    const kind = parseRequest(filePickerKindSchema, value) ?? 'config';
    const result = await dialog.showOpenDialog(pickerOptions[kind]);
    return result.canceled ? undefined : result.filePaths[0];
  });
  ipcMain.handle('dialog:pick-directory', async () => {
    const result = await dialog.showOpenDialog({ properties: ['openDirectory', 'createDirectory'] });
    return result.canceled ? undefined : result.filePaths[0];
  });
  ipcMain.handle('config:load', async (_event, value) =>
    loadTaskConfig(parseRequest(requiredPath, value)));
  ipcMain.handle('config:save-copy', async (_event, value) => {
    const content = parseRequest(configTextSchema, value);
    const result = await dialog.showSaveDialog({
      title: '另存配置副本',
      defaultPath: 'rtk-config.json',
      filters: [{ name: 'JSON 配置', extensions: ['json'] }],
    });
    if (result.canceled || !result.filePath) return undefined;
    await writeFile(result.filePath, content, { encoding: 'utf8', flag: 'wx' });
    return result.filePath;
  });
  ipcMain.handle('task:start', async (_event, value) =>
    {
      const request = parseRequest(taskDraftSchema, value);
      return taskManager.start({ config: parseSolverConfig(request.config), outputParentPath: request.outputParentPath });
    });
  ipcMain.handle('task:stop', async () => taskManager.stop());
  ipcMain.handle('result:read', async (_event, value) => {
    const request = parseRequest(z.object({ filePath: requiredPath, baseStation: z.unknown().optional() }).strict(), value);
    const baseStation = request.baseStation == null ? null : parseSolverConfig({ base_station: request.baseStation }).base_station;
    return readResultFile(request.filePath, baseStation);
  });
  ipcMain.handle('settings:get', async () => readSettings(settingsPath));
  ipcMain.handle('settings:save', async (_event, value) =>
    writeSettings(settingsPath, parseRequest(settingsSchema, value)));

  return taskManager.subscribe(publishTaskEvent);
};
