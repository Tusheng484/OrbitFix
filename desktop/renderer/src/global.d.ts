import type { RtkDesktopApi } from '../../shared/contracts';

declare global {
  interface Window {
    rtkDesktop: RtkDesktopApi;
  }
}

export {};
