import { serializeSolverConfig } from '../shared/solver-config';
import { contextBridge, ipcRenderer } from 'electron';
import type { RtkDesktopApi } from '../shared/contracts';

const api: RtkDesktopApi = {
  pickFile: (kind) => ipcRenderer.invoke('dialog:pick-file', kind),
  pickDirectory: () => ipcRenderer.invoke('dialog:pick-directory'),
  loadConfig: (filePath) => ipcRenderer.invoke('config:load', filePath),
  saveConfigCopy: (content) => ipcRenderer.invoke('config:save-copy', content),
  startTask: (draft) => ipcRenderer.invoke('task:start', { ...draft, config: serializeSolverConfig(draft.config) }),
  stopTask: () => ipcRenderer.invoke('task:stop'),
  onTaskEvent: (listener) => {
    const wrapped = (_event: Electron.IpcRendererEvent, value: Parameters<typeof listener>[0]): void => listener(value);
    ipcRenderer.on('task:event', wrapped);
    return () => ipcRenderer.removeListener('task:event', wrapped);
  },
  getSettings: () => ipcRenderer.invoke('settings:get'),
  saveSettings: (settings) => ipcRenderer.invoke('settings:save', settings),
  readResultFile: (filePath, baseStation) => ipcRenderer.invoke('result:read', { filePath, baseStation }),
};

const rtkDesktop = Object.freeze(api);

contextBridge.exposeInMainWorld('rtkDesktop', rtkDesktop);
