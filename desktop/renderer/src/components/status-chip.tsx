import React from 'react';
import { Chip, type ChipProps } from '@mui/material';
import type { TaskRuntimeState } from '../../../shared/contracts';

interface StatusChipProps {
  status: TaskRuntimeState | 'fixed' | 'float' | 'dgnss' | 'spp' | 'invalid' | string;
  size?: 'small' | 'medium';
}

const statusMap: Record<string, { label: string; color: ChipProps['color'] }> = {
  // Runtime states
  idle: { label: '空闲', color: 'default' },
  validating: { label: '校验中', color: 'info' },
  starting: { label: '启动中', color: 'info' },
  running: { label: '运行中', color: 'primary' },
  stopping: { label: '停止中', color: 'warning' },
  completed: { label: '已完成', color: 'success' },
  failed: { label: '失败', color: 'error' },

  // Solution status
  fixed: { label: '固定解 (Fixed)', color: 'success' },
  float: { label: '浮点解 (Float)', color: 'warning' },
  dgnss: { label: '差分解 (DGNSS)', color: 'info' },
  spp: { label: '单点解 (SPP)', color: 'secondary' },
  invalid: { label: '无效解 (Invalid)', color: 'error' },
};

export const StatusChip: React.FC<StatusChipProps> = ({ status, size = 'small' }) => {
  const config = statusMap[status.toLowerCase()] ?? {
    label: status,
    color: 'default',
  };

  return (
    <Chip
      label={config.label}
      color={config.color}
      size={size}
      sx={{ fontWeight: 600, fontSize: '0.75rem' }}
    />
  );
};
