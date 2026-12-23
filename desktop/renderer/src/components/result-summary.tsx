import React from 'react';
import { Box, Card, CardContent, Grid, LinearProgress, Typography } from '@mui/material';
import type { ResultSummary as SummaryType } from '../../../shared/contracts';

interface ResultSummaryProps {
  summary: SummaryType;
}

export const ResultSummaryCard: React.FC<ResultSummaryProps> = ({ summary }) => {
  const total = summary.totalEpochs;
  const fixRate = total > 0 ? ((summary.fixedEpochs / total) * 100).toFixed(1) : '—';

  return (
    <Card sx={{ mb: 3 }}>
      <CardContent>
        <Typography variant="h6" gutterBottom>
          解算质量统计
        </Typography>

        <Box sx={{ mb: 2 }}>
          <Box sx={{ display: 'flex', justifyContent: 'space-between', mb: 0.5 }}>
            <Typography variant="body2" color="text.secondary">
              固定率 (Fixed Rate)
            </Typography>
            <Typography variant="body2" sx={{ fontWeight: 600, color: 'success.main' }}>
              {total ? `${fixRate}% (${summary.fixedEpochs}/${total})` : '— / 暂无历元'}
            </Typography>
          </Box>
          <LinearProgress
            variant="determinate"
            value={total > 0 ? (summary.fixedEpochs / total) * 100 : 0}
            color="success"
            sx={{ height: 8, borderRadius: 4 }}
          />
        </Box>

        <Box sx={{ display: 'flex', flexWrap: 'wrap', gap: 2, mt: 2 }}>
          <Box sx={{ minWidth: 100 }}>
            <Typography variant="caption" color="text.secondary">总历元数</Typography>
            <Typography variant="body1" sx={{ fontWeight: 600 }}>{summary.totalEpochs}</Typography>
          </Box>
          <Box sx={{ minWidth: 100 }}>
            <Typography variant="caption" color="text.secondary">固定解 (Fixed)</Typography>
            <Typography variant="body1" sx={{ fontWeight: 600, color: 'success.main' }}>{summary.fixedEpochs}</Typography>
          </Box>
          <Box sx={{ minWidth: 100 }}>
            <Typography variant="caption" color="text.secondary">浮点解 (Float)</Typography>
            <Typography variant="body1" sx={{ fontWeight: 600, color: 'warning.main' }}>{summary.floatEpochs}</Typography>
          </Box>
          <Box sx={{ minWidth: 100 }}>
            <Typography variant="caption" color="text.secondary">差分解 (DGNSS)</Typography>
            <Typography variant="body1" sx={{ fontWeight: 600, color: 'info.main' }}>{summary.dgnssEpochs}</Typography>
          </Box>
          <Box sx={{ minWidth: 100 }}>
            <Typography variant="caption" color="text.secondary">单点解 (SPP)</Typography>
            <Typography variant="body1" sx={{ fontWeight: 600, color: 'secondary.main' }}>{summary.sppEpochs}</Typography>
          </Box>
          <Box sx={{ minWidth: 100 }}>
            <Typography variant="caption" color="text.secondary">无效解 (Invalid)</Typography>
            <Typography variant="body1" sx={{ fontWeight: 600, color: 'error.main' }}>{summary.invalidEpochs}</Typography>
          </Box>
        </Box>
      </CardContent>
    </Card>
  );
};
