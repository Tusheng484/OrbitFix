import React from 'react';
import { Box, Typography } from '@mui/material';
import type { SolverConfigForm } from '../../../shared/solver-config';
import { ConfigFields } from './config-fields';
import { FileField } from './file-field';

interface Props {
  config: SolverConfigForm;
  onChange(config: SolverConfigForm): void;
  outputParentPath: string;
  onOutputParentPath(path: string): void;
  errors: Record<string, string>;
  disabled: boolean;
}

export const DataFields: React.FC<Props> = (props) => <>
  <Typography variant="body2" color="text.secondary" sx={{ mb: 2 }}>
    先确认流动站、基站角色与文件来源；基站坐标应与输入数据使用同一参考框架。
  </Typography>
  <ConfigFields {...props} scope="data" />
  <Box sx={{ maxWidth: 760 }}>
    <FileField label="输出父目录" value={props.outputParentPath} onChange={props.onOutputParentPath}
      pickerKind="directory" disabled={props.disabled} error={props.errors.outputParentPath} />
  </Box>
</>;
