import React from 'react';
import { Box, Typography } from '@mui/material';
import { LogPanel } from '../components/log-panel';
import { useTaskStore } from '../state/task-store';
import type { TaskEvent } from '../../../shared/contracts';

interface LogsPageProps {
  events?: TaskEvent[];
}

export const LogsPage: React.FC<LogsPageProps> = ({ events: propsEvents }) => {
  const store = useTaskStore();
  const events = propsEvents ?? store.events;

  return (
    <Box sx={{ p: 3, maxWidth: 1200, mx: 'auto', height: 'calc(100vh - 100px)' }}>
      <Box sx={{ mb: 2 }}>
        <Typography variant="h5" gutterBottom>
          运行日志
        </Typography>
        <Typography variant="body2" color="text.secondary">
          实时捕获 C++ CLI 标准输出、标准错误与求解器事件流
        </Typography>
      </Box>

      <Box sx={{ height: 'calc(100% - 70px)' }}>
        <LogPanel events={events} onClear={store.clearLogs} />
      </Box>
    </Box>
  );
};
