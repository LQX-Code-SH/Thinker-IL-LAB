export type LeaseState =
  | "idle"
  | "rme_control"
  | "deploying"
  | "inferencing"
  | "replaying"
  | "estopped";

export type JobState = "queued" | "running" | "succeeded" | "failed" | "stopped";

export interface HealthInfo {
  status: "ok" | "degraded";
  version: string;
  transport: string;
  execution_target: string;
  rme_reachable: boolean;
  detail: string;
}

export interface RobotProfile {
  robot_id: string;
  display_name: string;
  transport: "rme" | "legacy_ros2";
  execution_target: string;
  rme_model: string;
  hand_type: string;
  action_dim: number;
  joint_names: string[];
  camera_bindings: Record<string, unknown>;
  safety_limits: Record<string, unknown>;
  maturity: "validated" | "dry_run" | "sdk_pending";
}

export interface RobotStatus {
  robot_id: string;
  connected: boolean;
  estopped: boolean;
  lease: LeaseState;
  lease_owner: string | null;
  joint_positions: number[];
  joint_names: string[];
  heartbeat_age_ms: number | null;
  note: string;
}

export interface LeaseInfo {
  state: LeaseState;
  owner: string | null;
  reason: string;
  can_control: boolean;
}

export interface DatasetInfo {
  name: string;
  path: string;
  codebase_version: string;
  fps: number;
  total_episodes: number;
  total_frames: number;
  robot_type: string;
  observation_dim: number;
  action_dim: number;
  cameras: string[];
}

export interface EpisodeInfo {
  episode_index: number;
  num_frames: number;
  duration_sec: number;
  task_index: number;
  video_path: string | null;
  thumbnail_url: string | null;
}

export interface JobInfo {
  job_id: string;
  state: JobState;
  stage: string;
  progress: number;
  dataset: string;
  output_dir: string;
  created_at: string;
  updated_at: string;
  error: string | null;
  checkpoints: string[];
}

export interface JobMetrics {
  job_id: string;
  step: number;
  loss: number | null;
  learning_rate: number | null;
  grad_norm: number | null;
}

export interface RuntimeStatus {
  runtime_id: string;
  robot_id: string;
  mode: string;
  state: "starting" | "running" | "stopped" | "failed";
  policy_ref: string;
  started_at: string;
  error: string | null;
}

export interface HubTask {
  task_id: string;
  kind: string;
  repo_id: string;
  state: "uploading" | "done" | "failed";
  progress: number;
  error: string | null;
}
