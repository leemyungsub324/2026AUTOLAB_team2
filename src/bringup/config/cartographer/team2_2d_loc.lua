-- Cartographer pure localization: 저장한 지도(.pbstream)에 맞춰 위치만 찾는다. 지도는 늘리지 않는다.
include "team2_2d.lua"

TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}
POSE_GRAPH.optimize_every_n_nodes = 10      -- 자주 맞춰서 차선 구간(벽 없음)의 표류를 줄인다
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
POSE_GRAPH.global_sampling_ratio = 0.003

return options
