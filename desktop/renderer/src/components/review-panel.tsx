import React from 'react';
import { Alert, Box, Button, Card, CardContent, Divider, List, ListItem, Typography } from '@mui/material';
import PlayArrowIcon from '@mui/icons-material/PlayArrow';
import type { TaskDraft } from '../../../shared/contracts';

interface Props {
  draft: TaskDraft;
  errors: Record<string, string>;
  onFocusField(fieldPath: string): void;
  onStart(): void;
  disabled?: boolean;
}

const fieldName = (path: string): string => ({
  'config.input.rover.path': '流动站观测文件',
  'config.input.base.path': '基站观测文件',
  'config.input.navigation': '导航文件',
  outputParentPath: '输出父目录',
  'config.systems': '卫星系统',
  'config.model.quality_profile': '观测质量模型',
}[path] ?? path.replace(/^config\./, ''));

export const ReviewPanel: React.FC<Props> = ({ draft, errors, onFocusField, onStart, disabled = false }) => <Box>
  <Card sx={{ mb: 2 }}><CardContent>
    <Typography component="h3" variant="h6" sx={{ mb: 2 }}>任务摘要</Typography>
    <Box sx={{ display: 'grid', gridTemplateColumns: { xs: '1fr', md: 'repeat(2, minmax(0, 1fr))' }, gap: 2 }}>
      <div><Typography variant="caption" color="text.secondary">流动站</Typography><Typography sx={{ overflowWrap: 'anywhere' }}>{draft.config.input.rover.path || '未选择'}</Typography></div>
      <div><Typography variant="caption" color="text.secondary">基站</Typography><Typography sx={{ overflowWrap: 'anywhere' }}>{draft.config.input.base?.path || '当前模式不使用或未选择'}</Typography></div>
      <div><Typography variant="caption" color="text.secondary">估计器 / 模式</Typography><Typography>{draft.config.estimator} / {draft.config.mode}</Typography></div>
      <div><Typography variant="caption" color="text.secondary">卫星系统</Typography><Typography>{draft.config.systems.join('、') || '未选择'}</Typography></div>
      <div><Typography variant="caption" color="text.secondary">接收机组合</Typography><Typography>{draft.config.receiver_pair_class}</Typography></div>
      <div><Typography variant="caption" color="text.secondary">固定策略</Typography>
        <Typography>{draft.config.ambiguity.enabled ? [
          draft.config.ambiguity.allow_partial ? '部分固定' : '全部目标星',
          draft.config.ambiguity.allow_single_constellation ? '允许星座回退' : '不回退',
          draft.config.ambiguity.joint_direction_gate_enabled ? '联合方向' : '逐星座方向',
        ].join(' · ') : '关闭'}</Typography></div>
      {draft.config.ambiguity.subset_mode === 'shadow' && <div><Typography variant="caption" color="text.secondary">候选评估</Typography><Typography>旁路试算 · 正式解不变</Typography></div>}
      <div><Typography variant="caption" color="text.secondary">Ratio 门限</Typography><Typography>{draft.config.ambiguity.ratio_threshold}</Typography></div>
      <div><Typography variant="caption" color="text.secondary">输出父目录</Typography><Typography sx={{ overflowWrap: 'anywhere' }}>{draft.outputParentPath || '未选择'}</Typography></div>
    </Box>
  </CardContent></Card>
  {Object.keys(errors).length > 0 && <Alert severity="error" sx={{ mb: 2 }}>
    <Typography component="h3" variant="subtitle1">启动前需要修正 {Object.keys(errors).length} 项</Typography>
    <List dense sx={{ py: 0 }}>
      {Object.entries(errors).map(([path, message]) => <ListItem key={path} disableGutters sx={{ py: 0 }}>
        <Button size="small" color="error" onClick={() => onFocusField(path)} sx={{ textAlign: 'left', justifyContent: 'flex-start' }}>
          {fieldName(path)}：{message}
        </Button>
      </ListItem>)}
    </List>
  </Alert>}
  <Divider sx={{ my: 2 }} />
  <Box sx={{ display: 'flex', justifyContent: 'flex-end' }}>
    <Button variant="contained" startIcon={<PlayArrowIcon />} onClick={onStart} disabled={disabled}>启动解算</Button>
  </Box>
</Box>;
