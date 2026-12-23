import React from 'react';
import {
  Box, CssBaseline, Divider, IconButton, List, ListItemButton, ListItemIcon,
  ListItemText, ThemeProvider, Tooltip, Typography,
} from '@mui/material';
import DashboardCustomizeOutlinedIcon from '@mui/icons-material/DashboardCustomizeOutlined';
import FolderOpenOutlinedIcon from '@mui/icons-material/FolderOpenOutlined';
import TerminalOutlinedIcon from '@mui/icons-material/TerminalOutlined';
import SettingsOutlinedIcon from '@mui/icons-material/SettingsOutlined';
import GpsFixedIcon from '@mui/icons-material/GpsFixed';
import Brightness4Icon from '@mui/icons-material/Brightness4';
import Brightness7Icon from '@mui/icons-material/Brightness7';

import { TaskProvider, useTaskStore } from './state/task-store';
import type { PrimaryNavigationTab } from './state/workspace-model';
import { createAppTheme } from './theme';
import { StatusChip } from './components/status-chip';
import { TaskPage } from './pages/task-page';
import { AnalysisPage } from './pages/analysis-page';
import { LogsPage } from './pages/logs-page';
import { SettingsPage } from './pages/settings-page';

const items: { tab: PrimaryNavigationTab; label: string; icon: React.ReactNode }[] = [
  { tab: 'workspace', label: '任务工作台', icon: <DashboardCustomizeOutlinedIcon /> },
  { tab: 'results', label: '结果文件', icon: <FolderOpenOutlinedIcon /> },
  { tab: 'logs', label: '运行日志', icon: <TerminalOutlinedIcon /> },
  { tab: 'settings', label: '设置', icon: <SettingsOutlinedIcon /> },
];

const MainLayout: React.FC = () => {
  const { currentTab, setCurrentTab, runtimeState, themeMode, updateSettings, settings } = useTaskStore();
  const active = items.find((item) => item.tab === currentTab) ?? items[0];
  const toggleTheme = () => void updateSettings({ ...settings, theme: themeMode === 'light' ? 'dark' : 'light' });
  const content = currentTab === 'results' ? <AnalysisPage />
    : currentTab === 'logs' ? <LogsPage />
      : currentTab === 'settings' ? <SettingsPage /> : <TaskPage />;

  return <Box sx={{ display: 'flex', minHeight: '100vh', bgcolor: 'background.default' }}>
    <Box component="aside" sx={{
      width: 194, flexShrink: 0, position: 'sticky', top: 0, height: '100vh', bgcolor: 'background.default',
      borderRight: '1px solid', borderColor: 'divider', display: 'flex', flexDirection: 'column',
      '@media (max-width:1100px)': { width: 72 },
    }}>
      <Box sx={{ display: 'flex', alignItems: 'center', gap: 1.25, height: 62, px: 2.25, color: 'primary.main', '@media (max-width:1100px)': { px: 2.5 } }}>
        <GpsFixedIcon aria-hidden="true" sx={{ fontSize: 26 }} />
        <Box sx={{ '@media (max-width:1100px)': { display: 'none' } }}>
          <Typography sx={{ fontWeight: 800, letterSpacing: 0.3, lineHeight: 1.2 }}>OrbitFix</Typography>
          <Typography variant="caption" color="text.secondary">GNSS  /  0.2</Typography>
        </Box>
      </Box>
      <Divider />
      <Box component="nav" aria-label="主导航" sx={{ display: 'flex', flexDirection: 'column', flex: 1, p: 1 }}>
        <List sx={{ p: 0, flex: 1 }}>
          {items.map((item) => <Tooltip key={item.tab} title={item.label} placement="right">
            <ListItemButton
              aria-label={item.label}
              aria-current={currentTab === item.tab ? 'page' : undefined}
              selected={currentTab === item.tab}
              onClick={() => setCurrentTab(item.tab)}
              sx={{ mb: 0.5, minHeight: 44, borderRadius: '30px', px: 1.5,
                '&.Mui-selected': { bgcolor: 'action.selected', color: 'primary.main', fontWeight: 700 },
                '@media (max-width:1100px)': { justifyContent: 'center', px: 1 },
              }}
            >
              <ListItemIcon sx={{ color: 'inherit', minWidth: 38, '@media (max-width:1100px)': { minWidth: 0 } }}>{item.icon}</ListItemIcon>
              <ListItemText primary={item.label} slotProps={{ primary: { sx: { fontSize: 14, fontWeight: currentTab === item.tab ? 700 : 500 } } }} sx={{ '@media (max-width:1100px)': { display: 'none' } }} />
            </ListItemButton>
          </Tooltip>)}
        </List>
      </Box>
      <Box sx={{ m: 1.5, px: 2, py: 2, borderTop: '1px solid', borderColor: 'divider', '@media (max-width:1100px)': { display: 'none' } }}>
        <Typography color="text.secondary" sx={{ font: '11px Consolas, monospace', letterSpacing: 1.5 }}>RTK / MULTI-GNSS</Typography>
        <Typography variant="caption" color="text.secondary">GPS · BDS · Galileo</Typography>
      </Box>
    </Box>
    <Box sx={{ minWidth: 0, flex: 1, display: 'flex', flexDirection: 'column' }}>
      <Box component="header" sx={{ height: 62, flexShrink: 0, px: { xs: 2, md: 3 }, display: 'flex', alignItems: 'center', justifyContent: 'space-between', gap: 2, bgcolor: 'background.default', borderBottom: '1px solid', borderColor: 'divider' }}>
        <Box sx={{ minWidth: 0 }}>
          <Typography component="h1" variant="h5" noWrap sx={{ fontSize: 16, fontWeight: 600 }}>{active.label}</Typography>
        </Box>
        <Box sx={{ display: 'flex', alignItems: 'center', gap: 1.5 }}>
          <StatusChip status={runtimeState} />
          <Tooltip title={themeMode === 'dark' ? '切换浅色主题' : '切换深色主题'}>
            <IconButton onClick={toggleTheme} aria-label={themeMode === 'dark' ? '切换浅色主题' : '切换深色主题'}>
              {themeMode === 'dark' ? <Brightness7Icon /> : <Brightness4Icon />}
            </IconButton>
          </Tooltip>
        </Box>
      </Box>
      <Box component="main" sx={{ flex: 1, minWidth: 0, overflow: 'auto', px: { xs: 2, md: 3 }, py: 3 }}>
        <Box sx={{ width: '100%', maxWidth: 1500, mx: 'auto' }}>{content}</Box>
      </Box>
    </Box>
  </Box>;
};

const ThemedApp: React.FC = () => {
  const { themeMode } = useTaskStore();
  const theme = React.useMemo(() => createAppTheme(themeMode), [themeMode]);
  return <ThemeProvider theme={theme}><CssBaseline /><MainLayout /></ThemeProvider>;
};

export const App: React.FC = () => <TaskProvider><ThemedApp /></TaskProvider>;
