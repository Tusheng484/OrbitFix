import React, { useState, useRef, useEffect, useMemo } from 'react';
import {
  Box,
  Button,
  Card,
  CardContent,
  CardHeader,
  Checkbox,
  Divider,
  FormControlLabel,
  IconButton,
  InputAdornment,
  TextField,
  Typography,
} from '@mui/material';
import SearchIcon from '@mui/icons-material/Search';
import ContentCopyIcon from '@mui/icons-material/ContentCopy';
import DeleteIcon from '@mui/icons-material/Delete';
import type { TaskEvent } from '../../../shared/contracts';

interface LogPanelProps {
  events: TaskEvent[];
  onClear?: () => void;
}

export const LogPanel: React.FC<LogPanelProps> = ({ events, onClear }) => {
  const [filterText, setFilterText] = useState('');
  const [onlyErrors, setOnlyErrors] = useState(false);
  const [autoScroll, setAutoScroll] = useState(true);
  const logEndRef = useRef<HTMLDivElement>(null);

  const filteredEvents = useMemo(() => {
    return events.filter((e) => {
      if (onlyErrors && e.type !== 'error') return false;
      if (filterText.trim()) {
        const text = filterText.toLowerCase();
        return (
          e.message.toLowerCase().includes(text) ||
          (e.taskId && e.taskId.toLowerCase().includes(text)) ||
          e.type.toLowerCase().includes(text)
        );
      }
      return true;
    });
  }, [events, onlyErrors, filterText]);

  useEffect(() => {
    if (autoScroll && logEndRef.current) {
      logEndRef.current.scrollTop = logEndRef.current.scrollHeight;
    }
  }, [filteredEvents, autoScroll]);

  const handleCopy = async () => {
    const text = filteredEvents
      .map((e) => `[${e.timestamp}] [${e.type.toUpperCase()}] ${e.message}`)
      .join('\n');
    try {
      await navigator.clipboard.writeText(text);
    } catch (err) {
      console.error('Failed to copy logs', err);
    }
  };

  const getEventColor = (type: TaskEvent['type']) => {
    switch (type) {
      case 'error':
        return '#f44336';
      case 'state':
        return '#2196f3';
      case 'progress':
        return '#4caf50';
      case 'log':
      default:
        return 'inherit';
    }
  };

  return (
    <Card sx={{ display: 'flex', flexDirection: 'column', height: '100%' }}>
      <CardHeader
        title="运行日志"
        subheader={`共 ${events.length} 条事件${filteredEvents.length !== events.length ? ` (已过滤: ${filteredEvents.length})` : ''}`}
        action={
          <Box sx={{ display: 'flex', gap: 1, alignItems: 'center' }}>
            <Button
              size="small"
              variant="outlined"
              startIcon={<ContentCopyIcon />}
              onClick={handleCopy}
            >
              复制
            </Button>
            {onClear && (
              <IconButton size="small" onClick={onClear} title="清空日志">
                <DeleteIcon fontSize="small" />
              </IconButton>
            )}
          </Box>
        }
      />
      <Divider />
      <Box sx={{ p: 1.5, display: 'flex', gap: 2, alignItems: 'center', flexWrap: 'wrap' }}>
        <TextField
          size="small"
          placeholder="搜索日志..."
          value={filterText}
          onChange={(e) => setFilterText(e.target.value)}
          slotProps={{
            input: {
              startAdornment: (
                <InputAdornment position="start">
                  <SearchIcon fontSize="small" />
                </InputAdornment>
              ),
            },
          }}
          sx={{ minWidth: 200, flex: 1 }}
        />
        <FormControlLabel
          control={
            <Checkbox
              size="small"
              checked={onlyErrors}
              onChange={(e) => setOnlyErrors(e.target.checked)}
            />
          }
          label="仅错误"
        />
        <FormControlLabel
          control={
            <Checkbox
              size="small"
              checked={autoScroll}
              onChange={(e) => setAutoScroll(e.target.checked)}
            />
          }
          label="自动滚动"
        />
      </Box>
      <Divider />
      <CardContent
        ref={logEndRef}
        sx={{
          flex: 1,
          p: 1.5,
          bgcolor: 'background.default',
          fontFamily: 'Consolas, "Courier New", monospace',
          fontSize: '0.82rem',
          overflowY: 'auto',
          maxHeight: 500,
          whiteSpace: 'pre-wrap',
          wordBreak: 'break-word',
        }}
      >
        {filteredEvents.length === 0 ? (
          <Typography variant="body2" color="text.secondary" sx={{ textAlign: 'center', py: 4 }}>
            暂无日志记录
          </Typography>
        ) : (
          filteredEvents.map((e, idx) => (
            <Box
              key={idx}
              sx={{
                py: 0.3,
                borderBottom: '1px solid',
                borderColor: 'action.hover',
                color: getEventColor(e.type),
              }}
            >
              <Typography
                component="span"
                sx={{
                  color: 'text.secondary',
                  fontSize: '0.75rem',
                  mr: 1,
                  display: 'inline-block',
                  userSelect: 'none',
                }}
              >
                [{e.timestamp.slice(11, 19)}]
              </Typography>
              <Typography
                component="span"
                sx={{
                  fontWeight: 600,
                  fontSize: '0.75rem',
                  mr: 1,
                  textTransform: 'uppercase',
                  color: getEventColor(e.type),
                }}
              >
                [{e.type}]
              </Typography>
              <span>{e.message}</span>
            </Box>
          ))
        )}
      </CardContent>
    </Card>
  );
};
