import React from 'react';
import { Box, Button, Typography } from '@mui/material';
import KeyboardArrowDownIcon from '@mui/icons-material/KeyboardArrowDown';
import KeyboardArrowUpIcon from '@mui/icons-material/KeyboardArrowUp';
import type { SolverConfigForm } from '../../../shared/solver-config';
import { ConfigFields } from './config-fields';

interface Props {
  config: SolverConfigForm;
  onChange(config: SolverConfigForm): void;
  outputParentPath: string;
  onOutputParentPath(path: string): void;
  errors: Record<string, string>;
  disabled: boolean;
  advancedOpen: boolean;
  onAdvancedOpenChange(open: boolean): void;
}

export const SolverFields: React.FC<Props> = ({ advancedOpen, onAdvancedOpenChange, ...fields }) => <>
  <Typography variant="body2" color="text.secondary" sx={{ mb: 2 }}>
    先选择观测星座与固定策略，再检查门限。残差检验和速度门限位于高级参数。
  </Typography>
  <ConfigFields {...fields} scope="solver-basic" />
  <Box sx={{ mb: 2 }}>
    <Button variant="outlined" aria-expanded={advancedOpen} onClick={() => onAdvancedOpenChange(!advancedOpen)}
      startIcon={advancedOpen ? <KeyboardArrowUpIcon /> : <KeyboardArrowDownIcon />}>
      {advancedOpen ? '收起高级参数' : '展开高级参数'}
    </Button>
  </Box>
  {advancedOpen && <ConfigFields {...fields} scope="solver-advanced" />}
</>;
