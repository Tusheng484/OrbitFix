import React from 'react';
import { Box, Button, CircularProgress, Dialog, DialogActions, DialogContent, DialogContentText, DialogTitle } from '@mui/material';
import { useState } from 'react';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import StopIcon from '@mui/icons-material/Stop';
import PauseIcon from '@mui/icons-material/Pause';
import RefreshIcon from '@mui/icons-material/Refresh';
import { useTaskStore } from '../state/task-store';

interface TaskControlsProps {
  canStart?: boolean;
}

export const TaskControls: React.FC<TaskControlsProps> = ({ canStart = true }) => {
  const { runtimeState, draft, pauseRefresh, setPauseRefresh, startTask, stopTask } = useTaskStore();
  const [confirmStop, setConfirmStop] = useState(false);

  const isRunning = runtimeState === 'running';
  const isStarting = runtimeState === 'starting' || runtimeState === 'validating';
  const isStopping = runtimeState === 'stopping';
  const isBusy = isRunning || isStarting || isStopping;
  const isTcpRealtime = Boolean(draft.config.input.rover.tcp || draft.config.input.base?.tcp);

  return (
    <Box sx={{ display: 'flex', gap: 2, alignItems: 'center', flexWrap: 'wrap' }}>
      {canStart && <Button
        variant="contained"
        color="primary"
        startIcon={isStarting ? <CircularProgress size={20} color="inherit" /> : <PlayArrowIcon />}
        onClick={startTask}
        disabled={isBusy || !canStart}
        aria-label="启动解算"
      >
        启动解算
      </Button>}

      {isRunning && (
        <Button
          variant="outlined"
          color={pauseRefresh ? 'success' : 'secondary'}
          startIcon={pauseRefresh ? <RefreshIcon /> : <PauseIcon />}
          onClick={() => setPauseRefresh(!pauseRefresh)}
          aria-label={pauseRefresh ? '恢复画面刷新' : '暂停画面刷新'}
        >
          {pauseRefresh ? '恢复画面刷新' : '暂停画面刷新'}
        </Button>
      )}

      <Button
        variant="outlined"
        color="error"
        startIcon={isStopping ? <CircularProgress size={20} color="inherit" /> : <StopIcon />}
        onClick={() => setConfirmStop(true)}
        disabled={!isRunning && !isStarting}
        aria-label="停止解算"
      >
        停止解算
      </Button>
      <Dialog open={confirmStop} onClose={() => setConfirmStop(false)} aria-labelledby="stop-task-title">
        <DialogTitle id="stop-task-title">停止当前解算？</DialogTitle>
        <DialogContent><DialogContentText>{isTcpRealtime ? '桌面会请求解算进程完成当前历元、保存正式结果并退出；若进程无响应，10 秒后会强制结束。已保存的结果会保留。' : '这会停止当前文件回放进程；已写入的结果仍保留在任务目录。'}</DialogContentText></DialogContent>
        <DialogActions><Button onClick={() => setConfirmStop(false)}>继续运行</Button><Button color="error" variant="contained" onClick={() => { setConfirmStop(false); void stopTask(); }}>确认停止</Button></DialogActions>
      </Dialog>
    </Box>
  );
};
