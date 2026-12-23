export type Vector3 = [number, number, number];
export type Estimator = 'spp_if' | 'spp_single' | 'code_dd' | 'gps_float_wls' | 'gps_float_ekf';
export type PositioningMode = 'static' | 'kinematic';
export type DynamicPositionModel = 'velocity' | 'white_noise_position';
export type NavigationPolicy = 'postprocess' | 'forward';
export type InputFormat = 'rinex3' | 'novatel_oem_binary';
export type DataKind = 'auto' | 'synthetic' | 'official_reencoded' | 'real_oem' | 'real_rinex' | 'unknown';
export type OutputFormat = 'csv' | 'jsonl';

export interface StationInputForm {
  format: InputFormat;
  path: string;
  station_id: string;
  approximate_xyz_m: Vector3 | null;
  data_kind: DataKind;
  tcp?: TcpStationInput;
}
export interface TcpStationInput {
  host: string; port: number; connect_timeout_ms: number; read_timeout_ms: number; max_retries: number;
  retry_backoff_base_s: number; max_queue_bytes: number; idle_timeout_ms: number;
}

export interface BaseStationForm {
  station: string;
  ecef_m: Vector3;
  frame: string;
  coordinate_epoch_year: number;
  coordinate_source: string;
  sigma_ecef_m: Vector3 | null;
  receiver: string;
  antenna: string;
  reference: 'monument' | 'antenna_reference_point';
  antenna_hen_m: Vector3;
  secondary_trusted_ecef_m: Vector3 | null;
  coordinate_tolerance_m: number;
}

export interface SolverConfigForm {
  schema_version: 1;
  estimator: Estimator;
  mode: PositioningMode;
  dynamic_position_model: DynamicPositionModel;
  process_noise_accel_m2_s3: number;
  position_process_noise_m2_per_s: number;
  ambiguity_process_noise_cycles2_per_s: number;
  sample_interval_s: number;
  reset_gap_s: number;
  navigation_policy: NavigationPolicy;
  systems: Array<'G' | 'C' | 'E'>;
  receiver_pair_class: string;
  residual_atmosphere: 'short_residual' | 'iono_estimated';
  ionosphere_prior_sigma_m: number;
  ionosphere_rw_m2_per_s: number;
  spp: { exclude_bds_geo: boolean; single_iono_sigma_m: number };
  filter: { initialization_max_code_rms_m: number | null; initialization_max_phase_rms_m: number | null };
  input: {
    rover: StationInputForm;
    base: StationInputForm | null;
    navigation: string[];
    bds_orbit_catalog: string;
    oem_block_size: number;
  };
  realtime: { max_duration_s: number };
  sync: {
    tolerance_unit: 'seconds' | 'nanoseconds';
    tolerance_s: number;
    tolerance_ns: number;
    wait_timeout_s: number;
    max_age_s: number;
    max_epochs: number;
  };
  model: {
    quality_profile: 'general' | 'task1_strict';
    elevation_deg: number;
    minimum_cn0_dbhz: number;
    code_a_m: number;
    code_b_m: number;
    phase_a_m: number;
    phase_b_m: number;
    troposphere: 'standard_saastamoinen' | 'off';
    ionosphere: 'gps_if';
  };
  base_station: BaseStationForm | null;
  ambiguity: {
    enabled: boolean;
    min_satellites: number;
    min_dd_directions: number;
    min_continuous_seconds: number;
    min_elevation_deg: number;
    ratio_threshold: number;
    max_search_nodes: number;
    ratio_s1_epsilon: number;
    ratio_s2_diff_epsilon: number;
    max_global_residual_chi2_factor: number;
    max_single_residual_sigma: number;
    max_position_mahalanobis2: number;
    velocity_gate_enabled: boolean;
    max_velocity_mahalanobis2: number;
    position_model_floor_m2: number;
    hold: false;
    par: 'off';
    ffrt: false;
    method: 'lambda';
    receiver_pair_class: string;
    allow_single_constellation: boolean;
    allow_partial: boolean;
    subset_mode?: 'legacy' | 'shadow';
    joint_direction_gate_enabled: boolean;
  };
  output: {
    console_output: boolean;
    solution_file: string;
    overwrite: boolean;
    format: OutputFormat;
    summary_file: string;
    preparation: {
      enabled: boolean;
      schema_version: string;
      base_observations_file: string;
      rover_observations_file: string;
      prepared_epochs_file: string;
      summary_file: string;
      overwrite: boolean;
      matrix_audit_gpst_seconds: number[];
      matrix_audit_satellites: string[];
    };
  };
}

type JsonObject = Record<string, any>;
const object = (value: unknown): JsonObject => value && typeof value === 'object' && !Array.isArray(value) ? value as JsonObject : {};
const number = (value: unknown, fallback: number): number => typeof value === 'number' && Number.isFinite(value) ? value : fallback;
const optionalNumber = (value: unknown): number | null => typeof value === 'number' && Number.isFinite(value) ? value : null;
const string = (value: unknown, fallback: string): string => typeof value === 'string' ? value : fallback;
const bool = (value: unknown, fallback: boolean): boolean => typeof value === 'boolean' ? value : fallback;
const vector = (value: unknown, fallback: Vector3 | null): Vector3 | null =>
  Array.isArray(value) && value.length === 3 && value.every((item) => typeof item === 'number' && Number.isFinite(item))
    ? [value[0], value[1], value[2]] : fallback;

const defaultStation = (role: 'ROVE' | 'BASE'): StationInputForm => ({
  format: 'novatel_oem_binary', path: '', station_id: role,
  approximate_xyz_m: null, data_kind: 'unknown',
});
export const defaultTcpStationInput = (): TcpStationInput => ({ host: '127.0.0.1', port: 3001, connect_timeout_ms: 5000, read_timeout_ms: 100, max_retries: 10, retry_backoff_base_s: 1, max_queue_bytes: 8388608, idle_timeout_ms: 15000 });

export const createDefaultSolverConfig = (): SolverConfigForm => ({
  schema_version: 1, estimator: 'gps_float_ekf', mode: 'static', sample_interval_s: 1,
  dynamic_position_model: 'velocity', process_noise_accel_m2_s3: 1,
  position_process_noise_m2_per_s: 0, ambiguity_process_noise_cycles2_per_s: 0,
  reset_gap_s: 60, navigation_policy: 'postprocess', systems: ['G', 'C'],
  receiver_pair_class: 'novatel_novatel', residual_atmosphere: 'short_residual',
  ionosphere_prior_sigma_m: 1, ionosphere_rw_m2_per_s: 0.0001,
  spp: { exclude_bds_geo: false, single_iono_sigma_m: 10 },
  filter: { initialization_max_code_rms_m: null, initialization_max_phase_rms_m: null },
  input: { rover: defaultStation('ROVE'), base: defaultStation('BASE'), navigation: [], bds_orbit_catalog: '', oem_block_size: 4096 },
  realtime: { max_duration_s: 0 },
  sync: { tolerance_unit: 'seconds', tolerance_s: 0.0001, tolerance_ns: 100000, wait_timeout_s: 2, max_age_s: 30, max_epochs: 1000 },
  model: { quality_profile: 'task1_strict', elevation_deg: 10, minimum_cn0_dbhz: 30, code_a_m: 0.3, code_b_m: 0.3, phase_a_m: 0.003, phase_b_m: 0.003, troposphere: 'standard_saastamoinen', ionosphere: 'gps_if' },
  base_station: { station: 'BASE', ecef_m: [0, 0, 0], frame: 'WGS84', coordinate_epoch_year: new Date().getUTCFullYear(), coordinate_source: '', sigma_ecef_m: null, receiver: '', antenna: '', reference: 'monument', antenna_hen_m: [0, 0, 0], secondary_trusted_ecef_m: null, coordinate_tolerance_m: 0.05 },
  ambiguity: { enabled: true, min_satellites: 6, min_dd_directions: 5, min_continuous_seconds: 10, min_elevation_deg: 15, ratio_threshold: 3, max_search_nodes: 100000, ratio_s1_epsilon: 1e-12, ratio_s2_diff_epsilon: 1e-12, max_global_residual_chi2_factor: 5, max_single_residual_sigma: 5, max_position_mahalanobis2: 25, velocity_gate_enabled: true, max_velocity_mahalanobis2: 25, position_model_floor_m2: 0.25, hold: false, par: 'off', ffrt: false, method: 'lambda', receiver_pair_class: 'novatel_novatel', allow_single_constellation: true, allow_partial: true, joint_direction_gate_enabled: false },
  output: { console_output: true, solution_file: 'solution.jsonl', overwrite: true, format: 'jsonl', summary_file: 'solution-summary.json', preparation: { enabled: false, schema_version: '1.0.0', base_observations_file: '', rover_observations_file: '', prepared_epochs_file: '', summary_file: '', overwrite: true, matrix_audit_gpst_seconds: [], matrix_audit_satellites: [] } },
});

const parseStation = (value: unknown, role: 'ROVE' | 'BASE'): StationInputForm => {
  if (typeof value === 'string') return { ...defaultStation(role), format: 'rinex3', path: value, station_id: role === 'ROVE' ? 'rover' : 'base', data_kind: 'auto' };
  const source = object(value);
  const tcp = object(source.tcp);
  return {
    format: source.format === 'novatel_oem_binary' ? 'novatel_oem_binary' : 'rinex3',
    path: string(source.path, ''), station_id: string(source.station_id, role === 'ROVE' ? 'rover' : 'base'),
    approximate_xyz_m: vector(source.approximate_xyz_m, null),
    data_kind: ['synthetic', 'official_reencoded', 'real_oem', 'real_rinex', 'unknown'].includes(source.data_kind) ? source.data_kind : source.tcp ? 'unknown' : 'auto',
    ...(source.tcp && typeof source.tcp === 'object' ? { tcp: { host: string(tcp.host, '127.0.0.1'), port: number(tcp.port, 3001), connect_timeout_ms: number(tcp.connect_timeout_ms, 5000), read_timeout_ms: number(tcp.read_timeout_ms, 100), max_retries: number(tcp.max_retries, 10), retry_backoff_base_s: number(tcp.retry_backoff_base_s, 1), max_queue_bytes: number(tcp.max_queue_bytes, 8388608), idle_timeout_ms: number(tcp.idle_timeout_ms, 15000) } } : {}),
  };
};

export const parseSolverConfig = (value: unknown): SolverConfigForm => {
  const root = object(value); const defaults = createDefaultSolverConfig();
  const input = object(root.input); const sync = object(root.sync); const model = object(root.model);
  const ambiguity = object(root.ambiguity); const base = root.base_station == null ? null : object(root.base_station);
  if (root.systems !== undefined && (!Array.isArray(root.systems) || !root.systems.length ||
      new Set(root.systems).size !== root.systems.length ||
      root.systems.some((system: unknown) => !['G', 'C', 'E'].includes(String(system)) || typeof system !== 'string'))) {
    throw new Error('卫星系统必须是非空且不重复的 G、C、E 组合。');
  }
  if (ambiguity.subset_mode !== undefined && !['legacy', 'shadow'].includes(ambiguity.subset_mode)) {
    throw new Error('subset_mode 仅支持 legacy 或 shadow');
  }
  for (const key of ['allow_partial', 'allow_single_constellation', 'joint_direction_gate_enabled']) {
    if (ambiguity[key] !== undefined && typeof ambiguity[key] !== 'boolean') throw new Error(key + ' 必须为布尔值');
  }
  if (![undefined, false, 'false', 'none', 'off'].includes(ambiguity.par)) {
    throw new Error('解算器不支持 par 模式，请使用 allow_partial 和 allow_single_constellation。');
  }
  if (ambiguity.hold === true || ambiguity.ffrt === true || (ambiguity.method != null && ambiguity.method !== 'lambda')) {
    throw new Error('当前解算器只支持 LAMBDA，不能启用 hold 或 FFRT。');
  }
  const output = object(root.output); const prep = object(output.preparation); const filter = object(root.filter); const spp = object(root.spp);
  const prediction = object(root.prediction);
  const realtime = object(root.realtime);
  const inputIsTcp = Boolean(object(input.rover).tcp || object(input.base).tcp);
  const stationValue = base?.station;
  const station = typeof stationValue === 'string' ? stationValue : string(object(stationValue).source, 'BASE');
  const hasToleranceNs = sync.tolerance_ns !== undefined;
  const result: SolverConfigForm = {
    ...defaults,
    schema_version: 1,
    estimator: ['spp_if', 'spp_single', 'code_dd', 'gps_float_wls', 'gps_float_ekf'].includes(root.estimator) ? root.estimator : defaults.estimator,
    mode: root.mode === 'kinematic' ? 'kinematic' : 'static',
    dynamic_position_model: prediction.dynamic_position_model === 'white_noise_position' ? 'white_noise_position' : 'velocity',
    process_noise_accel_m2_s3: number(prediction.process_noise_accel_m2_s3, defaults.process_noise_accel_m2_s3),
    position_process_noise_m2_per_s: number(prediction.position_process_noise_m2_per_s, defaults.position_process_noise_m2_per_s),
    ambiguity_process_noise_cycles2_per_s: number(prediction.ambiguity_process_noise_cycles2_per_s, defaults.ambiguity_process_noise_cycles2_per_s),
    sample_interval_s: number(root.sample_interval_s, defaults.sample_interval_s),
    reset_gap_s: number(root.reset_gap_s, number(filter.reset_gap_s, defaults.reset_gap_s)),
    // TCP input derives forward navigation; file replay uses postprocess by default.
    navigation_policy: inputIsTcp && (root.navigation_policy === undefined || root.navigation_policy === 'forward') ? 'forward' : 'postprocess',
    systems: Array.isArray(root.systems) ? [...root.systems] : ['G'],
    receiver_pair_class: string(root.receiver_pair_class, string(ambiguity.receiver_pair_class, defaults.receiver_pair_class)),
    residual_atmosphere: (root.residual_atmosphere ?? model.residual_atmosphere) === 'iono_estimated' ? 'iono_estimated' : 'short_residual',
    ionosphere_prior_sigma_m: number(root.ionosphere_prior_sigma_m, defaults.ionosphere_prior_sigma_m),
    ionosphere_rw_m2_per_s: number(root.ionosphere_rw_m2_per_s, defaults.ionosphere_rw_m2_per_s),
    spp: { exclude_bds_geo: bool(spp.exclude_bds_geo, false), single_iono_sigma_m: number(spp.single_iono_sigma_m, 10) },
    filter: { initialization_max_code_rms_m: optionalNumber(filter.initialization_max_code_rms_m), initialization_max_phase_rms_m: optionalNumber(filter.initialization_max_phase_rms_m) },
    input: {
      rover: parseStation(input.rover, 'ROVE'), base: input.base == null ? null : parseStation(input.base, 'BASE'),
      navigation: Array.isArray(input.navigation) ? input.navigation.filter((item: unknown): item is string => typeof item === 'string') : [],
      bds_orbit_catalog: string(input.bds_orbit_catalog, ''), oem_block_size: number(input.oem_block_size, defaults.input.oem_block_size),
    },
    realtime: { max_duration_s: number(realtime.max_duration_s, 0) },
    sync: { tolerance_unit: hasToleranceNs ? 'nanoseconds' : 'seconds', tolerance_s: number(sync.tolerance_s, defaults.sync.tolerance_s), tolerance_ns: number(sync.tolerance_ns, defaults.sync.tolerance_ns), wait_timeout_s: number(sync.wait_timeout_s, defaults.sync.wait_timeout_s), max_age_s: number(sync.max_age_s, defaults.sync.max_age_s), max_epochs: number(sync.max_epochs, defaults.sync.max_epochs) },
    model: { quality_profile: (model.quality_profile ?? root.quality_profile) === 'task1_strict' ? 'task1_strict' : 'general', elevation_deg: number(model.elevation_deg, defaults.model.elevation_deg), minimum_cn0_dbhz: number(model.minimum_cn0_dbhz, defaults.model.minimum_cn0_dbhz), code_a_m: number(model.code_a_m, defaults.model.code_a_m), code_b_m: number(model.code_b_m, defaults.model.code_b_m), phase_a_m: number(model.phase_a_m, defaults.model.phase_a_m), phase_b_m: number(model.phase_b_m, defaults.model.phase_b_m), troposphere: model.troposphere === 'off' ? 'off' : 'standard_saastamoinen', ionosphere: 'gps_if' },
    base_station: base ? { station, ecef_m: vector(base.ecef_m, defaults.base_station!.ecef_m)!, frame: string(base.frame, defaults.base_station!.frame), coordinate_epoch_year: number(base.coordinate_epoch_year, defaults.base_station!.coordinate_epoch_year), coordinate_source: string(base.coordinate_source, defaults.base_station!.coordinate_source), sigma_ecef_m: vector(base.sigma_ecef_m, null), receiver: string(base.receiver, defaults.base_station!.receiver), antenna: string(base.antenna, defaults.base_station!.antenna), reference: base.reference === 'antenna_reference_point' || base.reference === 'arp' ? 'antenna_reference_point' : 'monument', antenna_hen_m: vector(base.antenna_hen_m, [0, 0, 0])!, secondary_trusted_ecef_m: vector(base.secondary_trusted_ecef_m, null), coordinate_tolerance_m: number(base.coordinate_tolerance_m, 0.05) } : null,
    ambiguity: { ...(ambiguity.subset_mode ? { subset_mode: ambiguity.subset_mode } : {}), enabled: bool(ambiguity.enabled, false), min_satellites: number(ambiguity.min_satellites, defaults.ambiguity.min_satellites), min_dd_directions: number(ambiguity.min_dd_directions, defaults.ambiguity.min_dd_directions), min_continuous_seconds: number(ambiguity.min_continuous_seconds, defaults.ambiguity.min_continuous_seconds), min_elevation_deg: number(ambiguity.min_elevation_deg, defaults.ambiguity.min_elevation_deg), ratio_threshold: number(ambiguity.ratio_threshold, defaults.ambiguity.ratio_threshold), max_search_nodes: number(ambiguity.max_search_nodes, defaults.ambiguity.max_search_nodes), ratio_s1_epsilon: number(ambiguity.ratio_s1_epsilon, defaults.ambiguity.ratio_s1_epsilon), ratio_s2_diff_epsilon: number(ambiguity.ratio_s2_diff_epsilon, defaults.ambiguity.ratio_s2_diff_epsilon), max_global_residual_chi2_factor: number(ambiguity.max_global_residual_chi2_factor, defaults.ambiguity.max_global_residual_chi2_factor), max_single_residual_sigma: number(ambiguity.max_single_residual_sigma, defaults.ambiguity.max_single_residual_sigma), max_position_mahalanobis2: number(ambiguity.max_position_mahalanobis2, defaults.ambiguity.max_position_mahalanobis2), velocity_gate_enabled: bool(ambiguity.velocity_gate_enabled, defaults.ambiguity.velocity_gate_enabled), max_velocity_mahalanobis2: number(ambiguity.max_velocity_mahalanobis2, defaults.ambiguity.max_velocity_mahalanobis2), position_model_floor_m2: number(ambiguity.position_model_floor_m2, defaults.ambiguity.position_model_floor_m2), hold: false, par: 'off', ffrt: false, method: 'lambda', receiver_pair_class: string(root.receiver_pair_class, string(ambiguity.receiver_pair_class, defaults.receiver_pair_class)), allow_single_constellation: bool(ambiguity.allow_single_constellation, true), allow_partial: bool(ambiguity.allow_partial, true), joint_direction_gate_enabled: bool(ambiguity.joint_direction_gate_enabled, false) },
    output: { console_output: bool(output.console_output, true), solution_file: string(output.solution_file, defaults.output.solution_file), overwrite: bool(output.overwrite, defaults.output.overwrite), format: output.format === 'csv' ? 'csv' : 'jsonl', summary_file: string(output.summary_file, string(output.manifest_file, defaults.output.summary_file)), preparation: { enabled: bool(prep.enabled, false), schema_version: string(prep.schema_version, '1.0.0'), base_observations_file: string(prep.base_observations_file, ''), rover_observations_file: string(prep.rover_observations_file, ''), prepared_epochs_file: string(prep.prepared_epochs_file, ''), summary_file: string(prep.summary_file, ''), overwrite: bool(prep.overwrite, bool(output.overwrite, true)), matrix_audit_gpst_seconds: Array.isArray(prep.matrix_audit_gpst_seconds) ? prep.matrix_audit_gpst_seconds.filter((item: unknown): item is number => Number.isSafeInteger(item) && Number(item) > 0) : [], matrix_audit_satellites: Array.isArray(prep.matrix_audit_satellites) ? prep.matrix_audit_satellites.filter((item: unknown): item is string => typeof item === 'string') : [] } },
  };
  result.receiver_pair_class = result.ambiguity.receiver_pair_class || result.receiver_pair_class;
  return result;
};

const compact = (source: Record<string, unknown>): Record<string, unknown> => Object.fromEntries(Object.entries(source).filter(([, value]) => value !== '' && value !== null));
const stationJson = (station: StationInputForm): Record<string, unknown> => compact({ ...station, data_kind: station.data_kind === 'auto' ? null : station.data_kind, ...(station.tcp ? { path: null } : {}), approximate_xyz_m: station.approximate_xyz_m });

export const serializeSolverConfig = (config: SolverConfigForm): Record<string, unknown> => ({
  schema_version: 1, estimator: config.estimator, mode: config.mode,
  prediction: {
    dynamic_position_model: config.dynamic_position_model,
    process_noise_accel_m2_s3: config.process_noise_accel_m2_s3,
    position_process_noise_m2_per_s: config.position_process_noise_m2_per_s,
    ambiguity_process_noise_cycles2_per_s: config.ambiguity_process_noise_cycles2_per_s,
  },
  sample_interval_s: config.sample_interval_s, reset_gap_s: config.reset_gap_s,
  navigation_policy: config.navigation_policy, systems: config.systems,
  receiver_pair_class: config.receiver_pair_class, residual_atmosphere: config.residual_atmosphere,
  ionosphere_prior_sigma_m: config.ionosphere_prior_sigma_m, ionosphere_rw_m2_per_s: config.ionosphere_rw_m2_per_s,
  ...(config.input.rover.tcp || config.input.base?.tcp ? { realtime: config.realtime } : {}),
  spp: config.spp,
  ...(config.filter.initialization_max_code_rms_m !== null || config.filter.initialization_max_phase_rms_m !== null ? { filter: compact(config.filter as unknown as Record<string, unknown>) } : {}),
  input: compact({ rover: stationJson(config.input.rover), base: config.input.base && (config.input.base.path.trim() || config.input.base.tcp) ? stationJson(config.input.base) : null, navigation: config.input.navigation.length ? config.input.navigation : null, bds_orbit_catalog: config.input.bds_orbit_catalog, oem_block_size: config.input.oem_block_size }),
  sync: compact({ [config.sync.tolerance_unit === 'nanoseconds' ? 'tolerance_ns' : 'tolerance_s']: config.sync.tolerance_unit === 'nanoseconds' ? config.sync.tolerance_ns : config.sync.tolerance_s, wait_timeout_s: config.sync.wait_timeout_s, max_age_s: config.sync.max_age_s, max_epochs: config.sync.max_epochs }),
  model: { quality_profile: config.model.quality_profile, elevation_deg: config.model.elevation_deg, minimum_cn0_dbhz: config.model.minimum_cn0_dbhz, code_a_m: config.model.code_a_m, code_b_m: config.model.code_b_m, phase_a_m: config.model.phase_a_m, phase_b_m: config.model.phase_b_m, troposphere: config.model.troposphere, ionosphere: config.model.ionosphere },
  ...(config.base_station ? { base_station: compact(config.base_station as unknown as Record<string, unknown>) } : {}),
  ambiguity: { ...config.ambiguity },
  output: { console_output: config.output.console_output, solution_file: config.output.solution_file, overwrite: config.output.overwrite, format: config.output.format, summary_file: config.output.summary_file, preparation: compact({ ...config.output.preparation, matrix_audit_gpst_seconds: config.output.preparation.matrix_audit_gpst_seconds.length ? config.output.preparation.matrix_audit_gpst_seconds : null, matrix_audit_satellites: config.output.preparation.matrix_audit_satellites.length ? config.output.preparation.matrix_audit_satellites : null }) },
});

export type SolverConfigErrors = Record<string, string>;
export const validateSolverConfigForm = (config: SolverConfigForm): SolverConfigErrors => {
  const errors: SolverConfigErrors = {};
  const base = config.base_station;
  if (!base && !['spp_if', 'spp_single'].includes(config.estimator)) {
    errors.base_station = '差分解算需要基站坐标';
  }
  if (base) {
    if (base.ecef_m.every(value => value === 0)) errors['base_station.ecef_m'] = '请填写基站 ECEF 坐标';
    for (const key of ['coordinate_source', 'receiver', 'antenna'] as const) {
      if (!base[key].trim()) errors['base_station.' + key] = '请填写基站信息';
    }
  }
  const roverTcp = Boolean(config.input.rover.tcp);
  const baseTcp = Boolean(config.input.base?.tcp);
  const tcp = roverTcp || baseTcp;
  const hostValid = (host: string) => {
    if (host === 'localhost' || /^(?:(?:25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)\.){3}(?:25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)$/.test(host)) return true;
    if (!host.includes(':') || !/^[0-9a-fA-F:.]+$/.test(host)) return false;
    try { return new URL(`http://[${host}]/`).hostname.startsWith('['); } catch { return false; }
  };
  const validateTcp = (station: StationInputForm, key: string) => {
    if (!station.tcp) return;
    const endpoint = station.tcp;
    if (!hostValid(endpoint.host)) errors[`${key}.tcp.host`] = '仅支持 IPv4、IPv6 或 localhost';
    if (!Number.isSafeInteger(endpoint.port) || endpoint.port < 1 || endpoint.port > 65535) errors[`${key}.tcp.port`] = '端口范围为 1–65535';
    if (!Number.isSafeInteger(endpoint.connect_timeout_ms) || endpoint.connect_timeout_ms < 1 || endpoint.connect_timeout_ms > 60000) errors[`${key}.tcp.connect_timeout_ms`] = '范围为 1–60000 毫秒';
    if (!Number.isSafeInteger(endpoint.read_timeout_ms) || endpoint.read_timeout_ms < 1 || endpoint.read_timeout_ms > 1000) errors[`${key}.tcp.read_timeout_ms`] = '范围为 1–1000 毫秒';
    if (!Number.isSafeInteger(endpoint.max_queue_bytes) || endpoint.max_queue_bytes < 1 || endpoint.max_queue_bytes > 64 * 1024 * 1024) errors[`${key}.tcp.max_queue_bytes`] = '范围为 1–64 MiB';
    if (!Number.isSafeInteger(endpoint.idle_timeout_ms) || endpoint.idle_timeout_ms < 1 || endpoint.idle_timeout_ms > 3600000) errors[`${key}.tcp.idle_timeout_ms`] = '范围为 1–3600000 毫秒';
    if (!Number.isSafeInteger(endpoint.max_retries) || endpoint.max_retries < 0 || endpoint.max_retries > 1000000) errors[`${key}.tcp.max_retries`] = '范围为 0–1000000';
    if (!Number.isFinite(endpoint.retry_backoff_base_s) || endpoint.retry_backoff_base_s <= 0 || endpoint.retry_backoff_base_s > 60) errors[`${key}.tcp.retry_backoff_base_s`] = '范围为 (0, 60] 秒';
    if (station.format !== 'novatel_oem_binary') errors[`${key}.format`] = 'TCP 来源仅支持 NovAtel OEM 二进制';
    if (station.path.trim()) errors[`${key}.path`] = 'TCP 来源不能同时配置文件路径';
  };
  if (tcp) {
    validateTcp(config.input.rover, 'input.rover');
    const spp = ['spp_if', 'spp_single'].includes(config.estimator);
    if (spp) {
      if (!roverTcp) errors['input.rover.path'] = 'TCP SPP 必须包含流动站 TCP 来源';
      if (config.input.base && !baseTcp && config.input.base.path.trim()) errors['input.base.path'] = 'TCP 与文件来源不能混用';
    } else {
      if (!config.input.base) errors['input.base.path'] = 'TCP 差分解算需要同时配置基站';
      else if (!baseTcp) errors['input.base.path'] = '两站必须同时使用 TCP 来源';
      else if (!roverTcp) errors['input.rover.path'] = '两站必须同时使用 TCP 来源';
    }
    if (config.input.base) validateTcp(config.input.base, 'input.base');
    if (config.navigation_policy !== 'forward') errors.navigation_policy = 'TCP 实时解算必须使用 forward 导航策略';
  } else {
    if (config.navigation_policy !== 'postprocess') errors.navigation_policy = '文件回放必须使用 postprocess 导航策略';
    if (!config.input.rover.path.trim()) errors['input.rover.path'] = '流动站观测文件必填';
    if (!['spp_if', 'spp_single'].includes(config.estimator) && !config.input.base?.path.trim()) errors['input.base.path'] = '差分解算的基站观测文件必填';
  }
  if (!Number.isFinite(config.realtime.max_duration_s) || config.realtime.max_duration_s < 0) errors['realtime.max_duration_s'] = '必须为非负有限数';
  if (config.input.rover.format === 'rinex3' && config.input.navigation.length === 0) errors['input.navigation'] = 'RINEX 输入至少需要一个导航文件';
  const fix = config.ambiguity;
  if (fix.subset_mode === 'shadow' && !fix.enabled) errors['ambiguity.subset_mode'] = '旁路试算需要启用模糊度固定';
  if (config.systems.includes('E')) {
    if ([config.input.rover, config.input.base].some(station => station && (station.tcp || station.format !== 'rinex3'))) {
      errors.systems = 'Galileo 仅支持 RINEX 3 文件，请检查流动站与基站格式';
    }
    if (fix.joint_direction_gate_enabled) errors['ambiguity.joint_direction_gate_enabled'] = '含 Galileo 时请关闭 GPS/BDS 联合方向门限';
  }
  if (!Number.isInteger(fix.min_satellites) || fix.min_satellites < 6) errors['ambiguity.min_satellites'] = '最少卫星数须为不小于 6 的整数';
  if (!Number.isInteger(fix.min_dd_directions) || fix.min_dd_directions < 5) errors['ambiguity.min_dd_directions'] = '最少双差方向须为不小于 5 的整数';
  if (!Number.isFinite(fix.min_continuous_seconds) || fix.min_continuous_seconds <= 0) errors['ambiguity.min_continuous_seconds'] = '连续锁定时间须大于 0 秒';
  if (!Number.isFinite(fix.min_elevation_deg) || fix.min_elevation_deg < 0 || fix.min_elevation_deg > 90) errors['ambiguity.min_elevation_deg'] = '固定高度角须在 0° 到 90° 之间';
  if (!Number.isFinite(fix.ratio_threshold) || fix.ratio_threshold <= 1) errors['ambiguity.ratio_threshold'] = 'Ratio 阈值须大于 1';
  if (!Number.isSafeInteger(fix.max_search_nodes) || fix.max_search_nodes < 1) errors['ambiguity.max_search_nodes'] = '搜索节点上限须为正整数';
  if (config.systems.length === 0) errors.systems = '至少选择一个卫星系统';
  if (!(config.sample_interval_s > 0)) errors.sample_interval_s = '必须大于 0';
  if (config.mode !== 'kinematic' && config.dynamic_position_model === 'white_noise_position') errors.dynamic_position_model = '白噪声位置模型仅适用于动态模式';
  for (const key of ['process_noise_accel_m2_s3', 'position_process_noise_m2_per_s', 'ambiguity_process_noise_cycles2_per_s'] as const) {
    if (!Number.isFinite(config[key]) || config[key] < 0) errors[key] = '必须为非负有限数';
  }
  if (!Number.isFinite(config.ambiguity.max_velocity_mahalanobis2) || config.ambiguity.max_velocity_mahalanobis2 <= 0) errors['ambiguity.max_velocity_mahalanobis2'] = '必须大于 0';
  if (config.ambiguity.enabled && ['spp_if', 'spp_single', 'code_dd'].includes(config.estimator)) errors['ambiguity.enabled'] = '当前估计器不支持模糊度固定';
  if (!(config.spp.single_iono_sigma_m > 0)) errors['spp.single_iono_sigma_m'] = '必须大于 0';
  for (const key of ['initialization_max_code_rms_m', 'initialization_max_phase_rms_m'] as const) {
    const value = config.filter[key];
    if (value !== null && !(value > 0)) errors[`filter.${key}`] = '必须大于 0';
  }
  const prep = config.output.preparation;
  if (prep.matrix_audit_gpst_seconds.length > 16 || prep.matrix_audit_gpst_seconds.some((value) => !Number.isSafeInteger(value) || value <= 0)) errors['output.preparation.matrix_audit_gpst_seconds'] = '最多 16 个正整数 GPST 秒';
  if (prep.matrix_audit_satellites.length > 64 || prep.matrix_audit_satellites.some((value) => !/^[GCE](0[1-9]|[1-9][0-9])$/.test(value))) errors['output.preparation.matrix_audit_satellites'] = '最多 64 个 G01/C01/E01 格式的卫星';
  if (!prep.enabled && (prep.matrix_audit_gpst_seconds.length || prep.matrix_audit_satellites.length)) errors['output.preparation.enabled'] = '矩阵审计需要启用准备态输出';
  if (config.model.quality_profile === 'task1_strict' && (config.model.elevation_deg < 10 || config.model.minimum_cn0_dbhz < 30)) errors['model.quality_profile'] = '严格质量模式要求高度角至少 10°且 C/N0 至少 30 dB-Hz';
  return errors;
};

const baseArp = (base: BaseStationForm): Vector3 => {
  if (base.reference === 'antenna_reference_point') return [...base.ecef_m] as Vector3;
  const [h, east, north] = base.antenna_hen_m;
  const [x, y, z] = base.ecef_m;
  const longitude = Math.atan2(y, x);
  const p = Math.hypot(x, y);
  let latitude = Math.atan2(z, p * (1 - 6.6943799901413165e-3));
  for (let i = 0; i < 8; i += 1) {
    const sin = Math.sin(latitude); const n = 6378137 / Math.sqrt(1 - 6.6943799901413165e-3 * sin * sin);
    latitude = Math.atan2(z + 6.6943799901413165e-3 * n * sin, p);
  }
  const sl = Math.sin(longitude), cl = Math.cos(longitude), sp = Math.sin(latitude), cp = Math.cos(latitude);
  return [x - sl * east - sp * cl * north + cp * cl * h, y + cl * east - sp * sl * north + cp * sl * h, z + cp * north + sp * h];
};

export const ecefToEnu = (position: Vector3, base: BaseStationForm): Vector3 => {
  const origin = baseArp(base); const [x, y, z] = origin;
  const longitude = Math.atan2(y, x); const p = Math.hypot(x, y);
  let latitude = Math.atan2(z, p * (1 - 6.6943799901413165e-3));
  for (let i = 0; i < 8; i += 1) { const sin = Math.sin(latitude); const n = 6378137 / Math.sqrt(1 - 6.6943799901413165e-3 * sin * sin); latitude = Math.atan2(z + 6.6943799901413165e-3 * n * sin, p); }
  const dx = position[0] - x, dy = position[1] - y, dz = position[2] - z;
  const sl = Math.sin(longitude), cl = Math.cos(longitude), sp = Math.sin(latitude), cp = Math.cos(latitude);
  return [-sl * dx + cl * dy, -sp * cl * dx - sp * sl * dy + cp * dz, cp * cl * dx + cp * sl * dy + sp * dz].map((v) => Math.abs(v) < 1e-9 ? 0 : v) as Vector3;
};
