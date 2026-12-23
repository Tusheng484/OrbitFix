import React, { useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardContent,
  CardHeader,
  Divider,
  FormControl,
  FormControlLabel,
  FormLabel,
  Radio,
  RadioGroup,
  Slider,
  Snackbar,
  Typography,
} from '@mui/material';
import SaveIcon from '@mui/icons-material/Save';
import { FileField } from '../components/file-field';
import { useTaskStore } from '../state/task-store';
import type { DesktopSettings } from '../../../shared/contracts';

export const SettingsPage: React.FC = () => {
  const { settings, updateSettings } = useTaskStore();
  const [localSettings, setLocalSettings] = useState<DesktopSettings>({ ...settings });
  const [snackMessage, setSnackMessage] = useState<string | null>(null);
  const [errorMessage, setErrorMessage] = useState<string | null>(null);

  const handleSave = async () => {
    try {
      await updateSettings(localSettings);
      setSnackMessage('设置已成功保存');
      setErrorMessage(null);
    } catch (err: any) {
      setErrorMessage(`保存设置失败: ${err?.message || String(err)}`);
    }
  };

  return (
    <Box sx={{ p: 3, maxWidth: 800, mx: 'auto' }}>
      <Box sx={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', mb: 3 }}>
        <Box>
          <Typography variant="h5" gutterBottom>
            控制台设置
          </Typography>
          <Typography variant="body2" color="text.secondary">
            管理求解器可执行程序路径、显示主题及界面刷新间隔
          </Typography>
        </Box>
        <Button variant="contained" color="primary" startIcon={<SaveIcon />} onClick={handleSave}>
          保存设置
        </Button>
      </Box>

      {errorMessage && (
        <Alert severity="error" sx={{ mb: 3 }}>
          {errorMessage}
        </Alert>
      )}

      <Card sx={{ mb: 3 }}>
        <CardHeader title="界面与显示" />
        <Divider />
        <CardContent>
          <FormControl component="fieldset">
            <FormLabel component="legend">色彩主题</FormLabel>
            <RadioGroup
              row
              value={localSettings.theme}
              onChange={(e) => setLocalSettings({ ...localSettings, theme: e.target.value as any })}
            >
              <FormControlLabel value="system" control={<Radio />} label="跟随系统" />
              <FormControlLabel value="light" control={<Radio />} label="浅色模式 (Light)" />
              <FormControlLabel value="dark" control={<Radio />} label="深色模式 (Dark)" />
            </RadioGroup>
          </FormControl>
        </CardContent>
      </Card>

      <Card sx={{ mb: 3 }}>
        <CardHeader title="CLI 路径与默认目录" />
        <Divider />
        <CardContent>
          <FileField
            label="rtk_cli.exe 路径"
            value={localSettings.cliPath}
            onChange={(val) => setLocalSettings({ ...localSettings, cliPath: val })}
            pickerKind="executable"
            placeholder="留空则自动探测构建输出 build\ucrt64-debug\bin\rtk_cli.exe"
            helperText="仅支持命名为 rtk_cli.exe 的可执行文件"
          />

          <FileField
            label="默认输出父目录"
            value={localSettings.defaultOutputDirectory}
            onChange={(val) => setLocalSettings({ ...localSettings, defaultOutputDirectory: val })}
            pickerKind="directory"
            placeholder="选择本地输出目录"
            helperText="新建任务时的预设输出父目录"
          />
        </CardContent>
      </Card>

      <Card>
        <CardHeader title="性能与刷新" />
        <Divider />
        <CardContent>
          <Typography variant="subtitle2" gutterBottom>
            增量结果轮询间隔: {localSettings.refreshIntervalMs} 毫秒
          </Typography>
          <Typography variant="body2" color="text.secondary" sx={{ mb: 2 }}>
            控制从解算结果文件中读取新历元并更新图表界面的频率 (推荐 200 - 1000 ms)
          </Typography>
          <Slider
            value={localSettings.refreshIntervalMs}
            min={100}
            max={2000}
            step={100}
            marks={[
              { value: 100, label: '100ms' },
              { value: 500, label: '500ms (推荐)' },
              { value: 1000, label: '1s' },
              { value: 2000, label: '2s' },
            ]}
            valueLabelDisplay="auto"
            onChange={(_, val) => setLocalSettings({ ...localSettings, refreshIntervalMs: val as number })}
          />
        </CardContent>
      </Card>

      <Snackbar
        open={Boolean(snackMessage)}
        autoHideDuration={4000}
        onClose={() => setSnackMessage(null)}
        message={snackMessage}
      />
    </Box>
  );
};
