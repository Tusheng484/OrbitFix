import { app, BrowserWindow, dialog, ipcMain } from 'electron';
import { existsSync } from 'node:fs';
import path from 'node:path';
import { registerIpcHandlers, readSettings } from './ipc';
import { TaskManager } from './task-manager';

declare const MAIN_WINDOW_VITE_DEV_SERVER_URL: string | undefined;
declare const MAIN_WINDOW_VITE_NAME: string;

export const findDefaultCliPath = (appPath: string): string => {
  if (app.isPackaged) return path.resolve(appPath, '..', 'bin', 'rtk_cli.exe');
  const candidates = ['ucrt64-release', 'ucrt64-debug'].map(preset =>
    path.resolve(appPath, '..', 'build', preset, 'bin', 'rtk_cli.exe'));
  return candidates.find(candidate => existsSync(candidate)) ?? candidates[0];
};

const createWindow = (): void => {
  const window = new BrowserWindow({
    width: 1360,
    autoHideMenuBar: true,
    height: 900,
    webPreferences: {
      preload: path.join(__dirname, 'preload.js'),
      contextIsolation: true,
      nodeIntegration: false,
    },
  });

  if (MAIN_WINDOW_VITE_DEV_SERVER_URL) {
    void window.loadURL(MAIN_WINDOW_VITE_DEV_SERVER_URL);
  } else {
    void window.loadFile(path.join(__dirname, `../renderer/${MAIN_WINDOW_VITE_NAME}/index.html`));
  }
};

void app.whenReady().then(() => {
  const userDataPath = app.getPath('userData');
  const settingsPath = path.join(userDataPath, 'settings.json');
  const defaultCliPath = findDefaultCliPath(app.getAppPath());
  const taskManager = new TaskManager({
    taskRoot: path.join(userDataPath, 'tasks'),
    cliPath: async () => (await readSettings(settingsPath)).cliPath || defaultCliPath,
  });
  registerIpcHandlers({
    ipcMain,
    dialog,
    taskManager,
    settingsPath,
    publishTaskEvent: (event) => {
      for (const window of BrowserWindow.getAllWindows()) window.webContents.send('task:event', event);
    },
  });
  createWindow();

  app.on('activate', () => {
    if (BrowserWindow.getAllWindows().length === 0) {
      createWindow();
    }
  });
});

app.on('window-all-closed', () => {
  if (process.platform !== 'darwin') {
    app.quit();
  }
});
