import React from 'react';
import { Box, Button, Chip, Typography } from '@mui/material';
import type { OpenedResult } from '../../../shared/contracts';

interface Props { source: 'current' | 'file'; openedResult: OpenedResult | null; onSource(source: 'current' | 'file'): void; onOpen(): void; }

export const ResultSourceBar: React.FC<Props> = ({ source, openedResult, onSource, onOpen }) => <Box sx={{ display: 'flex', alignItems: 'center', gap: 1.5, flexWrap: 'wrap', mb: 2 }}>
  <Button variant={source === 'current' ? 'contained' : 'outlined'} onClick={() => onSource('current')}>当前任务</Button>
  <Button variant={source === 'file' ? 'contained' : 'outlined'} onClick={() => onSource('file')} disabled={!openedResult}>外部文件</Button>
  <Button variant="outlined" onClick={onOpen}>打开结果文件...</Button>
  <Chip label={source === 'current' ? '来源：当前任务' : '来源：外部文件'} color={source === 'current' ? 'primary' : 'secondary'} />
  {source === 'file' && openedResult && <Typography variant="body2" sx={{ overflowWrap: 'anywhere' }}>{openedResult.filePath} · 读取于 {new Date(openedResult.loadedAt).toLocaleString()}</Typography>}
</Box>;
