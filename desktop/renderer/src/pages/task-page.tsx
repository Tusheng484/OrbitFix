import React, { useEffect, useRef, useState } from 'react';
import { Alert, Box, Button, Snackbar, Typography } from '@mui/material';
import FolderOpenIcon from '@mui/icons-material/FolderOpen';
import SaveAsIcon from '@mui/icons-material/SaveAs';
import { DataFields } from '../components/data-fields';
import { SolverFields } from '../components/solver-fields';
import { ReviewPanel } from '../components/review-panel';
import { RunMonitor } from '../components/run-monitor';
import { useTaskStore } from '../state/task-store';
import type { WorkspaceStep } from '../state/workspace-model';
import { parseSolverConfig, serializeSolverConfig, validateSolverConfigForm } from '../../../shared/solver-config';

const stages: Array<{ step: WorkspaceStep; label: string }> = [
  { step: 'data', label: '数据输入' },
  { step: 'solver', label: '解算设置' },
  { step: 'review', label: '启动检查' },
  { step: 'monitor', label: '运行监看' },
  { step: 'result', label: '结果回顾' },
];

const fieldLabel: Record<string, string> = {
  'config.input.rover.path': '流动站观测文件 path',
  'config.input.base.path': '基站观测文件 path',
  'config.input.navigation': '添加导航文件',
  'config.systems': 'GPS (G)',
  'config.sample_interval_s': '采样间隔 sample_interval_s',
  'config.dynamic_position_model': '动态位置模型 dynamic_position_model',
  'config.process_noise_accel_m2_s3': '加速度过程噪声 qa (m²/s³)',
  'config.position_process_noise_m2_per_s': '位置过程噪声 qpos (m²/s)',
  'config.ambiguity_process_noise_cycles2_per_s': '模糊度过程噪声 qN (cycle²/s)',
  'config.ambiguity.max_velocity_mahalanobis2': '速度 Mahalanobis²',
  'config.ambiguity.joint_direction_gate_enabled': 'GPS/BDS 联合方向门限',
  'config.ambiguity.min_satellites': '最少卫星',
  'config.ambiguity.min_dd_directions': '最少双差方向',
  'config.ambiguity.min_continuous_seconds': '连续锁定',
  'config.ambiguity.min_elevation_deg': '固定高度角',
  'config.ambiguity.ratio_threshold': 'Ratio 阈值',
  'config.ambiguity.max_search_nodes': '搜索节点',
  'config.ambiguity.subset_mode': '候选评估 subset_mode',
  'config.ambiguity.enabled': '启用 ambiguity.enabled',
  'config.spp.single_iono_sigma_m': '单频电离层先验 single_iono_sigma_m',
  'config.filter.initialization_max_code_rms_m': '初始化码 RMS 门限 (m)',
  'config.filter.initialization_max_phase_rms_m': '初始化相位 RMS 门限 (m)',
  'config.output.preparation.matrix_audit_gpst_seconds': '矩阵审计 GPST 秒',
  'config.output.preparation.matrix_audit_satellites': '矩阵审计卫星',
  'config.output.preparation.enabled': '输出准备态 preparation.enabled',
  'config.model.quality_profile': '质量档案 quality_profile',
  outputParentPath: '输出父目录',
};

const advancedFields = ['config.ambiguity.', 'config.output.preparation.', 'config.model.'];

export const TaskPage: React.FC = () => {
  const store = useTaskStore();
  const { draft, setConfig, setDraft, workspaceStep, setWorkspaceStep, runtimeState, snapshot } = store;
  const [error, setError] = useState('');
  const [message, setMessage] = useState('');
  const [advancedOpen, setAdvancedOpen] = useState(false);
  const [showInputErrors, setShowInputErrors] = useState(false);
  const [focusPath, setFocusPath] = useState<string | null>(null);
  const nativeErrorRef = useRef<HTMLDivElement>(null);
  const busy = ['validating', 'starting', 'running', 'stopping'].includes(runtimeState);
  const nativeError = runtimeState === 'failed' && store.events.at(-1)?.type === 'error' ? store.events.at(-1)?.message : null;
  const reviewErrors = {
    ...Object.fromEntries(Object.entries(validateSolverConfigForm(draft.config)).map(([key, value]) => [`config.${key}`, value])),
    ...(!draft.outputParentPath.trim() ? { outputParentPath: '请选择输出目录' } : {}),
  };

  useEffect(() => { if (nativeError && workspaceStep === 'review') nativeErrorRef.current?.focus(); }, [nativeError, workspaceStep]);

  useEffect(() => {
    if (!focusPath) return;
    let targetPath = focusPath;
    if (targetPath === 'config.input.base.path' && !draft.config.input.base) targetPath = 'config.input.base.enabled';
    if (targetPath.startsWith('config.output.preparation.matrix_audit_') && !draft.config.output.preparation.enabled) targetPath = 'config.output.preparation.enabled';
    if (targetPath === 'config.spp.single_iono_sigma_m' && draft.config.estimator !== 'spp_single') targetPath = 'config.estimator';
    if (targetPath === 'config.dynamic_position_model' && draft.config.mode !== 'kinematic') targetPath = 'config.mode';
    if (targetPath === 'config.process_noise_accel_m2_s3' && draft.config.mode !== 'kinematic') targetPath = 'config.mode';
    else if (targetPath === 'config.process_noise_accel_m2_s3' && draft.config.dynamic_position_model !== 'velocity') targetPath = 'config.dynamic_position_model';
    if (targetPath === 'config.ambiguity.max_velocity_mahalanobis2' && !draft.config.ambiguity.enabled) targetPath = 'config.ambiguity.enabled';
    else if (targetPath === 'config.ambiguity.max_velocity_mahalanobis2' && !draft.config.ambiguity.velocity_gate_enabled) targetPath = draft.config.mode === 'kinematic' ? 'config.ambiguity.velocity_gate_enabled' : 'config.mode';
    const label = fieldLabel[targetPath] ?? ({ 'config.input.base.enabled': '启用基站输入 base', 'config.estimator': '估计器 estimator', 'config.mode': '定位模式 mode', 'config.ambiguity.velocity_gate_enabled': '启用速度一致性门禁' } as Record<string, string>)[targetPath];
    const combobox = label ? Array.from(document.querySelectorAll<HTMLElement>('[role="combobox"]')).find((item) =>
      item.getAttribute('aria-labelledby')?.split(' ').some((id) => document.getElementById(id)?.textContent?.includes(label))) : null;
    const fieldLabelNode = label ? Array.from(document.querySelectorAll('label')).find((item) => item.textContent?.includes(label)) : null;
    const control = combobox || (fieldLabelNode?.htmlFor ? document.getElementById(fieldLabelNode.htmlFor) : fieldLabelNode?.querySelector('input'))
      || (targetPath === 'config.input.navigation' ? Array.from(document.querySelectorAll('button')).find((item) => item.textContent?.includes(label)) : null);
    if (control) { control.focus(); setFocusPath(null); }
  }, [focusPath, workspaceStep, advancedOpen, draft]);

  const focusField = (path: string) => {
    const inputField = path.startsWith('config.input.') || path.startsWith('config.base_station') || path === 'outputParentPath';
    if (inputField) setShowInputErrors(true);
    setWorkspaceStep(inputField ? 'data' : 'solver');
    if (!inputField && advancedFields.some((prefix) => path.startsWith(prefix))) setAdvancedOpen(true);
    setFocusPath(path);
  };
  const load = async () => {
    try {
      const file = await window.rtkDesktop?.pickFile('config');
      if (!file) return;
      const content = await window.rtkDesktop.loadConfig(file);
      setConfig(parseSolverConfig(JSON.parse(content)));
      setError(''); setMessage(`已载入配置：${file}`);
    } catch (reason: any) { setError(`配置载入失败：${reason?.message ?? reason}`); }
  };
  const save = async () => {
    try {
      const content = `${JSON.stringify(serializeSolverConfig(draft.config), null, 2)}\n`;
      const file = await window.rtkDesktop?.saveConfigCopy(content);
      if (file) { setError(''); setMessage(`已另存配置副本：${file}`); }
    } catch (reason: any) { setError(`配置保存失败：${reason?.message ?? reason}`); }
  };
  const common = {
    config: draft.config, onChange: setConfig, outputParentPath: draft.outputParentPath,
    onOutputParentPath: (outputParentPath: string) => setDraft({ outputParentPath }),
    errors: workspaceStep === 'data' && !showInputErrors && !Object.keys(store.validationErrors).length
      ? {} : reviewErrors, disabled: busy,
  };
  return <Box sx={{ px: { xs: 0, md: 1.5 }, maxWidth: 1200, mx: 'auto' }}>
    <Box sx={{ display: 'flex', gap: 2, flexWrap: 'wrap', justifyContent: 'space-between', alignItems: 'center', mb: 2 }}>
      <Box sx={{ display: 'flex', gap: 2.5, alignItems: 'center' }}>
        <Box component="svg" aria-hidden="true" viewBox="0 0 132 76" sx={{ width: 125, display: { xs: 'none', lg: 'block' } }}>
          <circle cx="65" cy="38" r="29" fill="#d78765" />
          {[-26, 0, 26].map(angle => <ellipse key={angle} cx="66" cy="38" rx="64" ry="15"
            transform={`rotate(${angle} 66 38)`} stroke="currentColor" strokeWidth="1" fill="none" />)}
          <circle cx="13" cy="14" r="4" fill="currentColor" />
          <circle cx="126" cy="33" r="4" fill="#7c9077" />
          <circle cx="108" cy="58" r="4" fill="currentColor" />
        </Box>
        <Box>
          <Typography component="h2" sx={{ fontSize: { xs: 25, lg: 31 }, fontWeight: 700, lineHeight: 1.3 }}>
            {stages.find(stage => stage.step === workspaceStep)?.label}
            <Box component="span" sx={{ fontFamily: 'Georgia, serif', fontWeight: 400, color: 'text.secondary', ml: 1.5 }}>
              {['Observations', 'Solver', 'Review', 'Monitor', 'Results'][stages.findIndex(stage => stage.step === workspaceStep)]}
            </Box>
          </Typography>
          <Typography variant="body2" color="text.secondary" sx={{ mt: 0.5 }}>
            {draft.config.input.rover.tcp ? 'TCP 实时流' : '文件回放'}　/　{draft.config.systems.map(s => ({G:'GPS', C:'BDS', E:'Galileo'})[s]).join(' · ') || '未选择星座'}　/　{draft.config.mode === 'static' ? '静态' : '动态'}
          </Typography>
        </Box>
      </Box>
      <Box sx={{ display: 'flex', gap: 1, flexWrap: 'wrap' }}>
        <Button variant="outlined" startIcon={<FolderOpenIcon />} onClick={() => void load()} disabled={busy}>载入配置</Button>
        <Button variant="outlined" startIcon={<SaveAsIcon />} onClick={() => void save()} disabled={busy}>另存配置副本</Button>
      </Box>
    </Box>
    {error && <Alert severity="error" sx={{ mb: 2 }}>{error}</Alert>}
    <Box component="nav" aria-label="任务阶段" sx={{ display: 'flex', gap: 0.5, overflowX: 'auto', p: 0.6, mb: 2.5, bgcolor: 'background.paper', border: 1, borderColor: 'divider', borderRadius: '30px' }}>
      {stages.map(({ step, label }, index) => <Button key={step} variant={workspaceStep === step ? 'contained' : 'text'}
        aria-label={label} aria-current={workspaceStep === step ? 'step' : undefined} onClick={() => setWorkspaceStep(step)}
        disabled={(busy && index < 3) || (index > 2 && !snapshot && !busy) || (step === 'result' && busy)} sx={{ flex: '1 0 auto', minHeight: 30, transition: 'none', py: 0, whiteSpace: 'nowrap' }}>0{index + 1}　 {label}</Button>)}
    </Box>
    {workspaceStep === 'data' && <>
      <DataFields {...common} />
      <Box sx={{ display: 'flex', justifyContent: 'flex-end' }}><Button variant="contained" onClick={() => setWorkspaceStep('solver')}>下一步：解算设置</Button></Box>
    </>}
    {workspaceStep === 'solver' && <>
      <SolverFields {...common} advancedOpen={advancedOpen} onAdvancedOpenChange={setAdvancedOpen} />
      <Box sx={{ display: 'flex', justifyContent: 'space-between' }}><Button onClick={() => setWorkspaceStep('data')}>返回数据输入</Button><Button variant="contained" onClick={() => setWorkspaceStep('review')}>下一步：启动检查</Button></Box>
    </>}
    {workspaceStep === 'review' && <>
      {nativeError && <Alert ref={nativeErrorRef} tabIndex={-1} severity="error" sx={{ mb: 2 }}>原生校验或任务启动失败：{nativeError}</Alert>}
      <ReviewPanel draft={draft} errors={reviewErrors} onFocusField={focusField} onStart={() => void store.startTask()} disabled={busy} />
    </>}
    {(workspaceStep === 'monitor' || workspaceStep === 'result') && <RunMonitor />}
    <Snackbar open={Boolean(message)} autoHideDuration={4000} onClose={() => setMessage('')} message={message} />
  </Box>;
};
