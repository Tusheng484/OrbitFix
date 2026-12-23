import { createRoot } from 'react-dom/client';
import { App } from './app';

const root = document.getElementById('root');

if (!root) {
  throw new Error('Missing renderer root element.');
}

createRoot(root).render(<App />);
