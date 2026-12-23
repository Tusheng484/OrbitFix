import React from 'react';
import { Box, Button, Card, CardContent, CardHeader, Checkbox, Divider, FormControlLabel, MenuItem, Switch, TextField, Typography } from '@mui/material';
import AddIcon from '@mui/icons-material/Add';
import DeleteOutlineIcon from '@mui/icons-material/Delete';
import { defaultTcpStationInput, type SolverConfigForm, type StationInputForm } from '../../../shared/solver-config';
import { FileField } from './file-field';
import { VectorField } from './vector-field';

interface Props { config: SolverConfigForm; onChange(config: SolverConfigForm): void; outputParentPath: string; onOutputParentPath(value: string): void; errors?: Record<string, string>; disabled?: boolean; scope?: 'all' | 'data' | 'solver-basic' | 'solver-advanced'; }
const grid = { display: 'grid', gridTemplateColumns: { xs: '1fr', sm: 'repeat(2, minmax(0, 1fr))', lg: 'repeat(3, minmax(0, 1fr))' }, gap: 2 } as const;
const Section: React.FC<{ title: string; subtitle?: string; children: React.ReactNode }> = ({ title, subtitle, children }) => <Card sx={{ mb: 3 }}><CardHeader title={<Typography component="h3" variant="h6" sx={{ display: 'flex', alignItems: 'center', gap: 1.5, '&::before': { content: '""', width: 5, height: 5, bgcolor: 'text.primary', borderRadius: '50%', boxShadow: '7px 0 currentColor', mr: 1 } }}>{title}</Typography>} subheader={subtitle} /><Divider /><CardContent><Box sx={grid}>{children}</Box></CardContent></Card>;
const Numeric: React.FC<{ label: string; value: number; onChange(value: number): void; disabled?: boolean; disabledReason?: string; min?: number; max?: number; error?: string }> = ({ label, value, onChange, disabled, disabledReason, min, max, error }) => <TextField size="small" type="number" label={label} value={value} disabled={disabled} error={Boolean(error)} helperText={error ?? (disabled ? disabledReason : undefined)} onChange={(event) => onChange(Number(event.target.value))} slotProps={{ htmlInput: { min, max, step: 'any' } }} />;
const OptionalNumeric: React.FC<{ label: string; value: number | null; onChange(value: number | null): void; disabled?: boolean }> = ({ label, value, onChange, disabled }) => <TextField size="small" type="number" label={label} value={value ?? ''} disabled={disabled} onChange={(event) => onChange(event.target.value === '' ? null : Number(event.target.value))} slotProps={{ htmlInput: { min: 0, step: 'any' } }} helperText="留空表示不启用" />;
const Choice: React.FC<{ label: string; value: string | number; options: Array<[string | number, string]>; onChange(value: string): void; disabled?: boolean; disabledReason?: string }> = ({ label, value, options, onChange, disabled, disabledReason }) => <TextField select size="small" label={label} value={value} disabled={disabled} helperText={disabled ? disabledReason : undefined} onChange={(event) => onChange(event.target.value)}>{options.map(([key, text]) => <MenuItem key={key} value={key}>{text}</MenuItem>)}</TextField>;
const receiverPairOptions: Array<[string, string]> = [
  ['novatel_novatel', 'NovAtel / NovAtel'], ['igs_reference', 'IGS 参考站组合'],
  ['leica_leica', 'Leica / Leica'], ['trimble_trimble', 'Trimble / Trimble'], ['unknown', '未知 / 不固定'],
];

const StationFields: React.FC<{ title: string; station: StationInputForm; onChange(station: StationInputForm): void; errors?: Record<string, string>; prefix: string; disabled?: boolean }> = ({ title, station, onChange, errors = {}, prefix, disabled }) => <>
  <Typography variant="subtitle2" sx={{ gridColumn: '1 / -1', mt: 1 }}>{title}</Typography>
  <Choice label={`${title}来源 source`} value={station.tcp ? 'tcp' : 'file'} disabled={disabled} options={[["file", '本地文件'], ['tcp', 'TCP 实时流']]} onChange={(source) => onChange(source === 'tcp' ? { ...station, format: 'novatel_oem_binary', path: '', data_kind: station.tcp ? station.data_kind : 'unknown', tcp: station.tcp ?? defaultTcpStationInput() } : { ...station, path: '', tcp: undefined })} />
  <Choice label={`${title}格式 format`} value={station.format} disabled={disabled} options={[["novatel_oem_binary", 'NovAtel OEM 二进制'], ['rinex3', 'RINEX 3']]} onChange={(format) => onChange({ ...station, format: format as StationInputForm['format'] })} />
  <TextField size="small" label={`${title}站标识 station_id`} value={station.station_id} disabled={disabled} onChange={(event) => onChange({ ...station, station_id: event.target.value })} />
  <Choice label={`${title}数据类型 data_kind`} value={station.data_kind} disabled={disabled} options={['auto', 'synthetic', 'official_reencoded', 'real_oem', 'real_rinex', 'unknown'].map((value) => [value, value === 'auto' ? '自动识别' : value])} onChange={(data_kind) => onChange({ ...station, data_kind: data_kind as StationInputForm['data_kind'] })} />
  {station.tcp ? <>
    <TextField size="small" label={`${title}TCP 主机 host`} value={station.tcp.host} disabled={disabled} error={Boolean(errors[`config.${prefix}.tcp.host`])} helperText={errors[`config.${prefix}.tcp.host`]} onChange={(event) => onChange({ ...station, tcp: { ...station.tcp!, host: event.target.value } })} />
    <TextField size="small" type="number" label={`${title}TCP 端口 port`} value={station.tcp.port} disabled={disabled} error={Boolean(errors[`config.${prefix}.tcp.port`])} helperText={errors[`config.${prefix}.tcp.port`]} onChange={(event) => onChange({ ...station, tcp: { ...station.tcp!, port: Number(event.target.value) } })} />
    {([['connect_timeout_ms', '连接超时（毫秒）'], ['read_timeout_ms', '读取超时（毫秒）'], ['max_retries', '最大重连次数'], ['retry_backoff_base_s', '重连退避基数（秒）'], ['max_queue_bytes', '最大缓存字节'], ['idle_timeout_ms', '空闲超时（毫秒）']] as const).map(([key, label]) => <Numeric key={key} label={`${title}${label}`} value={station.tcp![key]} onChange={(value) => onChange({ ...station, tcp: { ...station.tcp!, [key]: value } })} disabled={disabled} min={0} error={errors[`config.${prefix}.tcp.${key}`]} />)}
    {errors[`config.${prefix}.path`] && <Typography color="error" variant="caption" sx={{ gridColumn: '1 / -1' }}>{errors[`config.${prefix}.path`]}</Typography>}
  </> : <Box sx={{ gridColumn: '1 / -1' }}><FileField label={`${title}观测文件 path`} value={station.path} onChange={(path) => onChange({ ...station, path })} pickerKind="observation" disabled={disabled} error={errors[`config.${prefix}.path`]} /></Box>}
  <VectorField label={`${title}近似坐标 approximate_xyz_m`} value={station.approximate_xyz_m} onChange={(approximate_xyz_m) => onChange({ ...station, approximate_xyz_m })} optional disabled={disabled} />
</>;

export const ConfigFields: React.FC<Props> = ({ config, onChange, outputParentPath, onOutputParentPath, errors = {}, disabled = false, scope = 'all' }) => {
  const patch = <K extends keyof SolverConfigForm>(key: K, value: SolverConfigForm[K]) => onChange({ ...config, [key]: value });
  const patchNested = <K extends 'input' | 'sync' | 'model' | 'ambiguity' | 'output'>(key: K, value: SolverConfigForm[K]) => patch(key, value);
  const data = scope === 'all' || scope === 'data';
  const basic = scope === 'all' || scope === 'solver-basic';
  const advanced = scope === 'all' || scope === 'solver-advanced';
  return <>
    {data && <Section title="输入与文件" subtitle="支持 OEM/RINEX 文件回放与 NovAtel OEM TCP 实时流">
      <StationFields title="流动站" station={config.input.rover} onChange={(rover) => {
        const hasTcp = Boolean(rover.tcp || config.input.base?.tcp);
        onChange({ ...config, input: { ...config.input, rover }, navigation_policy: hasTcp ? 'forward' : 'postprocess', realtime: hasTcp ? config.realtime : { max_duration_s: 0 } });
      }} prefix="input.rover" errors={errors} disabled={disabled} />
      <FormControlLabel control={<Switch checked={Boolean(config.input.base)} disabled={disabled} onChange={(_, checked) => patchNested('input', { ...config.input, base: checked ? { ...config.input.rover, station_id: 'BASE', path: '' } : null })} />} label="启用基站输入 base" sx={{ gridColumn: '1 / -1' }} />
      {config.input.base && <StationFields title="基站" station={config.input.base} onChange={(base) => {
        const hasTcp = Boolean(config.input.rover.tcp || base.tcp);
        onChange({ ...config, input: { ...config.input, base }, navigation_policy: hasTcp ? 'forward' : 'postprocess', realtime: hasTcp ? config.realtime : { max_duration_s: 0 } });
      }} prefix="input.base" errors={errors} disabled={disabled} />}
      <Typography variant="subtitle2" sx={{ gridColumn: '1 / -1' }}>导航文件 navigation</Typography>
      {config.input.navigation.map((file, index) => <Box key={`${index}-${file}`} sx={{ gridColumn: '1 / -1', display: 'flex', gap: 1 }}><Box sx={{ flex: 1 }}><FileField label={`导航文件 ${index + 1}`} value={file} onChange={(value) => { const navigation = [...config.input.navigation]; navigation[index] = value; patchNested('input', { ...config.input, navigation }); }} pickerKind="navigation" disabled={disabled} error={errors[`config.input.navigation.${index}`]} /></Box><Button aria-label={`删除导航文件 ${index + 1}`} onClick={() => patchNested('input', { ...config.input, navigation: config.input.navigation.filter((_, item) => item !== index) })}><DeleteOutlineIcon /></Button></Box>)}
      <Button startIcon={<AddIcon />} disabled={disabled} onClick={() => patchNested('input', { ...config.input, navigation: [...config.input.navigation, ''] })}>添加导航文件</Button>
      <Box sx={{ gridColumn: '1 / -1' }}><FileField label="BDS 轨道分类表 bds_orbit_catalog" value={config.input.bds_orbit_catalog} onChange={(bds_orbit_catalog) => patchNested('input', { ...config.input, bds_orbit_catalog })} pickerKind="orbit" disabled={disabled} /></Box>
      <Numeric label="OEM 块大小 oem_block_size" value={config.input.oem_block_size} onChange={(oem_block_size) => patchNested('input', { ...config.input, oem_block_size })} disabled={disabled} min={1} />
    </Section>}

    {basic && <Section title="星座与部分模糊度固定">
      <Box sx={{ gridColumn: { xs: '1 / -1', lg: 'span 2' }, display: 'flex', flexWrap: 'wrap', gap: 1 }}>
        {([['G', 'GPS (G)'], ['C', '北斗 (C)'], ['E', 'Galileo (E)']] as const).map(([id, label]) =>
          <FormControlLabel key={id} sx={{ m: 0, pr: 2, borderRadius: '24px', bgcolor: config.systems.includes(id) ? 'action.selected' : 'transparent' }}
            control={<Checkbox size="small" checked={config.systems.includes(id)} disabled={disabled}
              onChange={(_, checked) => patch('systems', checked ? [...config.systems, id] : config.systems.filter(item => item !== id))} />} label={label} />)}
      </Box>
      <Choice label="接收机组合 receiver_pair_class" value={config.receiver_pair_class} disabled={disabled} options={receiverPairOptions} onChange={(receiver_pair_class) => onChange({ ...config, receiver_pair_class, ambiguity: { ...config.ambiguity, receiver_pair_class } })} />
      {errors['config.systems'] && <Typography color="error" sx={{ gridColumn: '1 / -1' }}>{errors['config.systems']}</Typography>}
      {config.systems.includes('E') && <Typography variant="body2" color="text.secondary" sx={{ gridColumn: '1 / -1' }}>
        Galileo 使用 RINEX 3 双频观测（E1C / E5b Q）。固定已验证 Leica / Leica 组合，请按实际设备选择。
      </Typography>}
      <FormControlLabel control={<Switch checked={config.ambiguity.enabled} disabled={disabled} onChange={(_, enabled) => patchNested('ambiguity', { ...config.ambiguity, enabled })} />} label="启用 ambiguity.enabled" />
      <Box sx={{ gridColumn: { xs: '1 / -1', lg: 'span 2' }, alignSelf: 'center' }}>
        <Typography variant="body2" color="text.secondary">LAMBDA · {config.ambiguity.enabled
          ? [config.ambiguity.allow_partial ? '允许剔除不合格目标星' : '要求全部目标星合格',
            config.ambiguity.allow_single_constellation ? '允许星座回退' : '要求全部参与星座合格'].join(' / ')
          : '固定已关闭'}</Typography>
      </Box>
      {([
        ['allow_partial', '允许部分固定', '剔除不合格目标星后，剩余卫星仍须达到门限。'],
        ['allow_single_constellation', '允许星座回退', '允许使用可用的星座组合，必要时退至单星座。'],
        ['joint_direction_gate_enabled', 'GPS/BDS 联合方向门限', '仅适用于 GPS 与北斗，不能与 Galileo 同时启用。'],
      ] as const).map(([key, title, hint]) => {
        const joint = key === 'joint_direction_gate_enabled';
        const locked = !config.ambiguity.enabled || (joint && config.systems.includes('E'));
        return <Box key={key} sx={{ borderTop: 1, borderColor: 'divider', pt: 1 }}>
          <FormControlLabel label={title} control={<Switch checked={config.ambiguity[key]}
            disabled={disabled || (locked && !(joint && config.ambiguity[key]))}
            onChange={(_, value) => patchNested('ambiguity', { ...config.ambiguity, [key]: value })} />} />
          <Typography variant="body2" color="text.secondary">{hint}</Typography>
          <Typography variant="caption" color="text.secondary" sx={{ overflowWrap: 'anywhere' }}>{key}</Typography>
        </Box>;
      })}
      {errors['config.ambiguity.joint_direction_gate_enabled'] && <Typography color="error" sx={{ gridColumn: '1 / -1' }}>{errors['config.ambiguity.joint_direction_gate_enabled']}</Typography>}
      <Typography variant="subtitle2" sx={{ gridColumn: '1 / -1', borderTop: 1, borderColor: 'divider', pt: 1.5 }}>
        固定门限　·　LAMBDA
      </Typography>
      {([['min_satellites', '最少卫星'], ['min_dd_directions', '最少双差方向'], ['min_continuous_seconds', '连续锁定 (s)'], ['min_elevation_deg', '固定高度角 (°)'], ['ratio_threshold', 'Ratio 阈值'], ['max_search_nodes', '搜索节点上限']] as const).map(([key, label]) => <Numeric key={key} label={label} value={config.ambiguity[key]} error={errors[`config.ambiguity.${key}`]} onChange={(value) => patchNested('ambiguity', { ...config.ambiguity, [key]: value })} disabled={disabled || (!config.ambiguity.enabled && !errors[`config.ambiguity.${key}`])} />)}
    </Section>}

    {basic && <Section title="解算核心参数">
      <Choice label="配置版本 schema_version" value={config.schema_version} disabled disabledReason="当前程序仅支持配置版本 1" options={[[1, '1']]} onChange={() => undefined} />
      <Choice label="估计器 estimator" value={config.estimator} disabled={disabled} options={['spp_if', 'spp_single', 'code_dd', 'gps_float_wls', 'gps_float_ekf'].map((value) => [value, value])} onChange={(value) => patch('estimator', value as SolverConfigForm['estimator'])} />
      <Choice label="定位模式 mode" value={config.mode} disabled={disabled} options={[["static", '静态 static'], ['kinematic', '动态 kinematic']]} onChange={(value) => onChange({ ...config, mode: value as SolverConfigForm['mode'], dynamic_position_model: value === 'static' ? 'velocity' : config.dynamic_position_model })} />
      <Choice label="动态位置模型 dynamic_position_model" value={config.dynamic_position_model} disabled={disabled || config.mode !== 'kinematic'} disabledReason="仅动态模式可编辑" options={[["velocity", '位置与速度 EKF'], ['white_noise_position', '逐历元白噪声位置']]} onChange={(value) => patch('dynamic_position_model', value as SolverConfigForm['dynamic_position_model'])} />
      <Numeric label="加速度过程噪声 qa (m²/s³)" value={config.process_noise_accel_m2_s3} onChange={(value) => patch('process_noise_accel_m2_s3', value)} disabled={disabled || config.mode !== 'kinematic' || config.dynamic_position_model !== 'velocity'} disabledReason="仅动态速度模型使用" min={0} />
      <Numeric label="位置过程噪声 qpos (m²/s)" value={config.position_process_noise_m2_per_s} onChange={(value) => patch('position_process_noise_m2_per_s', value)} disabled={disabled} min={0} />
      <Numeric label="模糊度过程噪声 qN (cycle²/s)" value={config.ambiguity_process_noise_cycles2_per_s} onChange={(value) => patch('ambiguity_process_noise_cycles2_per_s', value)} disabled={disabled} min={0} />
      <Numeric label="采样间隔 sample_interval_s" value={config.sample_interval_s} onChange={(value) => patch('sample_interval_s', value)} disabled={disabled} min={0} />
      <Numeric label="重置间隔 reset_gap_s" value={config.reset_gap_s} onChange={(value) => patch('reset_gap_s', value)} disabled={disabled} min={0} />
      <Choice label="导航策略 navigation_policy" value={config.navigation_policy} disabled={disabled || !(config.input.rover.tcp || config.input.base?.tcp)} disabledReason="文件回放使用 postprocess" options={[["postprocess", '事后 postprocess'], ['forward', '实时 forward']]} onChange={(navigation_policy) => patch('navigation_policy', navigation_policy as SolverConfigForm['navigation_policy'])} />
      <Numeric label="实时运行时长 max_duration_s（0 表示手动停止）" value={config.realtime.max_duration_s} onChange={(max_duration_s) => patch('realtime', { max_duration_s })} disabled={disabled || !(config.input.rover.tcp || config.input.base?.tcp)} min={0} />
      <Choice label="残余大气 residual_atmosphere" value={config.residual_atmosphere} disabled={disabled} options={[["short_residual", '短基线残差'], ['iono_estimated', '估计电离层']]} onChange={(value) => patch('residual_atmosphere', value as SolverConfigForm['residual_atmosphere'])} />
      <Numeric label="电离层先验 ionosphere_prior_sigma_m" value={config.ionosphere_prior_sigma_m} onChange={(value) => patch('ionosphere_prior_sigma_m', value)} disabled={disabled || config.residual_atmosphere !== 'iono_estimated'} disabledReason="选择“估计电离层”后可编辑" />
      <Numeric label="电离层随机游走 ionosphere_rw_m2_per_s" value={config.ionosphere_rw_m2_per_s} onChange={(value) => patch('ionosphere_rw_m2_per_s', value)} disabled={disabled || config.residual_atmosphere !== 'iono_estimated'} disabledReason="选择“估计电离层”后可编辑" />
      <FormControlLabel control={<Switch checked={config.spp.exclude_bds_geo} disabled={disabled} onChange={(_, exclude_bds_geo) => patch('spp', { ...config.spp, exclude_bds_geo })} />} label="SPP 排除北斗 GEO" />
      <Numeric label="单频电离层先验 single_iono_sigma_m" value={config.spp.single_iono_sigma_m} onChange={(single_iono_sigma_m) => patch('spp', { ...config.spp, single_iono_sigma_m })} disabled={disabled || config.estimator !== 'spp_single'} disabledReason="选择 spp_single 后可编辑" min={0} />
      <OptionalNumeric label="初始化码 RMS 门限 (m)" value={config.filter.initialization_max_code_rms_m} onChange={(initialization_max_code_rms_m) => patch('filter', { ...config.filter, initialization_max_code_rms_m })} disabled={disabled} />
      <OptionalNumeric label="初始化相位 RMS 门限 (m)" value={config.filter.initialization_max_phase_rms_m} onChange={(initialization_max_phase_rms_m) => patch('filter', { ...config.filter, initialization_max_phase_rms_m })} disabled={disabled} />
    </Section>}

    {advanced && <Section title="同步参数">
      <Choice label="容差单位 tolerance" value={config.sync.tolerance_unit} disabled={disabled} options={[["seconds", '秒 tolerance_s'], ['nanoseconds', '纳秒 tolerance_ns']]} onChange={(value) => patchNested('sync', { ...config.sync, tolerance_unit: value as 'seconds' | 'nanoseconds' })} />
      {config.sync.tolerance_unit === 'seconds' ? <Numeric label="配对容差 tolerance_s" value={config.sync.tolerance_s} onChange={(tolerance_s) => patchNested('sync', { ...config.sync, tolerance_s })} disabled={disabled} /> : <Numeric label="配对容差 tolerance_ns" value={config.sync.tolerance_ns} onChange={(tolerance_ns) => patchNested('sync', { ...config.sync, tolerance_ns })} disabled={disabled} />}
      {([['wait_timeout_s', '等待超时 wait_timeout_s'], ['max_age_s', '最大龄期 max_age_s'], ['max_epochs', '最大缓存历元 max_epochs']] as const).map(([key, label]) => <Numeric key={key} label={label} value={config.sync[key]} onChange={(value) => patchNested('sync', { ...config.sync, [key]: value })} disabled={disabled} />)}
    </Section>}

    {advanced && <Section title="观测质量模型">
      <Choice label="质量档案 quality_profile" value={config.model.quality_profile} disabled={disabled} options={[["general", '通用 general'], ['task1_strict', '严格 task1_strict']]} onChange={(value) => patchNested('model', { ...config.model, quality_profile: value as any })} />
      {([['elevation_deg', '截止高度角 elevation_deg'], ['minimum_cn0_dbhz', '最小 C/N0 minimum_cn0_dbhz'], ['code_a_m', '码噪声 A code_a_m'], ['code_b_m', '码噪声 B code_b_m'], ['phase_a_m', '相位噪声 A phase_a_m'], ['phase_b_m', '相位噪声 B phase_b_m']] as const).map(([key, label]) => <Numeric key={key} label={label} value={config.model[key]} onChange={(value) => patchNested('model', { ...config.model, [key]: value })} disabled={disabled} />)}
      <Choice label="对流层模型 troposphere" value={config.model.troposphere} disabled={disabled} options={[["standard_saastamoinen", 'Saastamoinen'], ['off', '关闭']]} onChange={(value) => patchNested('model', { ...config.model, troposphere: value as any })} />
      <Choice label="电离层模型 ionosphere" value={config.model.ionosphere} disabled disabledReason="当前解算器固定使用此模型" options={[["gps_if", 'GPS 无电离层组合 gps_if']]} onChange={() => undefined} />
    </Section>}

    {data && <Section title="基站坐标">
      <FormControlLabel control={<Switch checked={Boolean(config.base_station)} disabled={disabled} onChange={(_, checked) => patch('base_station', checked ? { station: 'BASE', ecef_m: [0, 0, 0], frame: 'WGS84', coordinate_epoch_year: new Date().getUTCFullYear(), coordinate_source: '', sigma_ecef_m: null, receiver: '', antenna: '', reference: 'antenna_reference_point', antenna_hen_m: [0, 0, 0], secondary_trusted_ecef_m: null, coordinate_tolerance_m: 0.05 } : null)} />} label="启用 base_station" sx={{ gridColumn: '1 / -1' }} />
      {config.base_station && <>
        {([['station', '站名 station'], ['frame', '坐标框架 frame'], ['coordinate_source', '坐标来源 coordinate_source'], ['receiver', '接收机 receiver'], ['antenna', '天线 antenna']] as const).map(([key, label]) => <TextField key={key} size="small" label={label} value={config.base_station![key]} disabled={disabled} onChange={(event) => patch('base_station', { ...config.base_station!, [key]: event.target.value })} />)}
        <Numeric label="坐标历元 coordinate_epoch_year" value={config.base_station.coordinate_epoch_year} onChange={(value) => patch('base_station', { ...config.base_station!, coordinate_epoch_year: value })} disabled={disabled} />
        <Choice label="参考类型 reference" value={config.base_station.reference} disabled={disabled} options={[["monument", '标石 monument'], ['antenna_reference_point', '天线参考点 ARP']]} onChange={(value) => patch('base_station', { ...config.base_station!, reference: value as any })} />
        <Numeric label="坐标一致容差 coordinate_tolerance_m" value={config.base_station.coordinate_tolerance_m} onChange={(value) => patch('base_station', { ...config.base_station!, coordinate_tolerance_m: value })} disabled={disabled} />
        <VectorField label="基站 ECEF ecef_m" value={config.base_station.ecef_m} onChange={(ecef_m) => ecef_m && patch('base_station', { ...config.base_station!, ecef_m })} disabled={disabled} />
        <VectorField label="坐标标准差 sigma_ecef_m" value={config.base_station.sigma_ecef_m} onChange={(sigma_ecef_m) => patch('base_station', { ...config.base_station!, sigma_ecef_m })} optional disabled={disabled} />
        <VectorField label="天线偏心 antenna_hen_m" names={['H', 'E', 'N']} value={config.base_station.antenna_hen_m} onChange={(antenna_hen_m) => antenna_hen_m && patch('base_station', { ...config.base_station!, antenna_hen_m })} disabled={disabled} />
        <VectorField label="第二可信坐标 secondary_trusted_ecef_m" value={config.base_station.secondary_trusted_ecef_m} onChange={(secondary_trusted_ecef_m) => patch('base_station', { ...config.base_station!, secondary_trusted_ecef_m })} optional disabled={disabled} />
      </>}
    </Section>}

    {advanced && <Section title="模糊度固定">
      <Choice label="候选评估 subset_mode" value={config.ambiguity.subset_mode ?? 'legacy'}
        disabled={disabled} options={[['legacy', '原策略'], ['shadow', '旁路试算 · 正式解不变']]}
        onChange={value => patchNested('ambiguity', { ...config.ambiguity, subset_mode: value as 'legacy' | 'shadow' })} />
      {config.ambiguity.subset_mode === 'shadow' && <Typography variant="body2" color="text.secondary">
        旁路额外占用搜索预算和磁盘空间。任务目录中生成独立的 .shadow.jsonl 诊断文件。
      </Typography>}
      <Choice label="固定方法 method" value={config.ambiguity.method} disabled disabledReason="当前程序仅支持 LAMBDA" options={[["lambda", 'LAMBDA']]} onChange={() => undefined} />
      <Choice label="保留字段 par" value={config.ambiguity.par} disabled disabledReason="保留兼容字段；此设置不可用" options={[["off", '不支持 / 关闭']]} onChange={() => undefined} />
      <Choice label="FFRT 兼容字段 ffrt" value="false" disabled disabledReason="保留兼容字段；此设置不可用" options={[["false", '不支持 / 关闭']]} onChange={() => undefined} />
      {([['ratio_s1_epsilon', 'S1 epsilon ratio_s1_epsilon'], ['ratio_s2_diff_epsilon', 'S2 epsilon ratio_s2_diff_epsilon'], ['max_global_residual_chi2_factor', '全局残差因子'], ['max_single_residual_sigma', '单残差 Sigma'], ['max_position_mahalanobis2', '位置 Mahalanobis²'], ['max_velocity_mahalanobis2', '速度 Mahalanobis²'], ['position_model_floor_m2', '位置模型底噪']] as const).map(([key, label]) => <Numeric key={key} label={label} value={config.ambiguity[key]} error={errors[`config.ambiguity.${key}`]} onChange={(value) => patchNested('ambiguity', { ...config.ambiguity, [key]: value })} disabled={disabled || (!config.ambiguity.enabled && !errors[`config.ambiguity.${key}`]) || (key === 'max_velocity_mahalanobis2' && !config.ambiguity.velocity_gate_enabled)} />)}
      <FormControlLabel control={<Switch checked={config.ambiguity.velocity_gate_enabled} disabled={disabled || !config.ambiguity.enabled || config.mode !== 'kinematic' || config.dynamic_position_model !== 'velocity'} onChange={(_, velocity_gate_enabled) => patchNested('ambiguity', { ...config.ambiguity, velocity_gate_enabled })} />} label="启用速度一致性门禁" />
      <FormControlLabel control={<Switch checked={false} disabled />} label="保持固定 hold（当前不支持）" />
    </Section>}

    {advanced && <Section title="输出与准备态">
      {scope === 'all' && <Box sx={{ gridColumn: '1 / -1' }}><FileField label="输出父目录" value={outputParentPath} onChange={onOutputParentPath} pickerKind="directory" disabled={disabled} error={errors.outputParentPath} /></Box>}
      <Choice label="结果格式 format" value={config.output.format} disabled={disabled} options={[["jsonl", 'JSONL'], ['csv', 'CSV']]} onChange={(value) => patchNested('output', { ...config.output, format: value as any })} />
      <TextField size="small" label="结果文件名 solution_file" value={config.output.solution_file} disabled={disabled} onChange={(event) => patchNested('output', { ...config.output, solution_file: event.target.value })} helperText="运行时重定向到隔离任务目录" />
      <TextField size="small" label="摘要文件 summary_file" value={config.output.summary_file} disabled={disabled} onChange={(event) => patchNested('output', { ...config.output, summary_file: event.target.value })} helperText="兼容 manifest_file，运行时重定向" />
      <Box><FormControlLabel control={<Switch checked={config.output.console_output} disabled={disabled} onChange={(_, console_output) => patchNested('output', { ...config.output, console_output })} />} label="CLI 终端逐历元输出" /><Typography variant="caption" sx={{ display: 'block' }} color="text.secondary">用于直接运行 CLI；桌面实时监控始终启用</Typography></Box>
      <FormControlLabel control={<Switch checked={config.output.overwrite} disabled onChange={() => undefined} />} label="覆盖 overwrite（隔离目录固定开启）" />
      <FormControlLabel control={<Switch checked={config.output.preparation.enabled} disabled={disabled} onChange={(_, enabled) => patchNested('output', { ...config.output, preparation: { ...config.output.preparation, enabled } })} />} label="输出准备态 preparation.enabled" />
      <TextField size="small" label="准备态版本 schema_version" value={config.output.preparation.schema_version} disabled={disabled || !config.output.preparation.enabled} onChange={(event) => patchNested('output', { ...config.output, preparation: { ...config.output.preparation, schema_version: event.target.value } })} />
      <TextField size="small" label="矩阵审计 GPST 秒" value={config.output.preparation.matrix_audit_gpst_seconds.join(', ')} disabled={disabled || !config.output.preparation.enabled} onChange={(event) => patchNested('output', { ...config.output, preparation: { ...config.output.preparation, matrix_audit_gpst_seconds: event.target.value.trim() ? event.target.value.split(',').map((item) => Number(item.trim())) : [] } })} helperText={errors['config.output.preparation.matrix_audit_gpst_seconds'] ?? '逗号分隔，最多 16 个'} error={Boolean(errors['config.output.preparation.matrix_audit_gpst_seconds'])} />
      <TextField size="small" label="矩阵审计卫星" value={config.output.preparation.matrix_audit_satellites.join(', ')} disabled={disabled || !config.output.preparation.enabled} onChange={(event) => patchNested('output', { ...config.output, preparation: { ...config.output.preparation, matrix_audit_satellites: event.target.value.trim() ? event.target.value.split(',').map((item) => item.trim().toUpperCase()) : [] } })} helperText={errors['config.output.preparation.matrix_audit_satellites'] ?? 'G01、C01、E01，留空导出全部'} error={Boolean(errors['config.output.preparation.matrix_audit_satellites'])} />
      {([['base_observations_file', '基站观测 base_observations_file'], ['rover_observations_file', '流动站观测 rover_observations_file'], ['prepared_epochs_file', '准备历元 prepared_epochs_file'], ['summary_file', '准备态摘要 summary_file']] as const).map(([key, label]) => <TextField key={key} size="small" label={label} value={config.output.preparation[key]} disabled={disabled || !config.output.preparation.enabled} onChange={(event) => patchNested('output', { ...config.output, preparation: { ...config.output.preparation, [key]: event.target.value } })} helperText="运行时重定向到隔离任务目录" />)}
      <FormControlLabel control={<Switch checked={config.output.preparation.overwrite} disabled onChange={() => undefined} />} label="准备态覆盖 overwrite（隔离目录固定开启）" />
    </Section>}
  </>;
};
