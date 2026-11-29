/**
 * @file support_patch.h
 * @brief 작은 접촉 발 영역을 로컬 지도 안에 기억하고 계획 입력에 반영한다.
 * @version 0.0.6
 * @update 2026-11-29: 제거된 KF z drift 대응 설명을 현재 수명 계약으로 바꿈.
 * @update 2026-11-04: 접촉 셀의 최초 지도 좌표를 보존해 반복 재배치의 누적 이동을 방지함.
 */
#pragma once

#include <array>
#include <limits>
#include <optional>
#include "b2_terrain_planner/terrain.h"

namespace b2_terrain_planner {
// feet는 발 중심이다. 기록 시 반경을 한 번 빼서 지면 높이로 보관한다.
// stamps가 주어지면 기록한 셀에 stamp_sec을 적는다(수명 관리용, 선택적).
int ApplySupportPatches(HeightMap* map,
                        const std::array<Eigen::Vector3d, 4>& feet,
                        const std::array<bool, 4>& contacts, double half_width,
                        Eigen::MatrixXd* stamps = nullptr, double stamp_sec = 0.0,
                        double foot_radius = kDefaultFootRadius);
// 관측 지도와 별개인 접촉 증거. 로컬 지도 이동 시 겹치는 셀만 유지한다.
// 오래된 접촉이 현재 지형을 덮지 않도록 셀마다 관측 시각을 기록하고
// 적용 시 수명을 검사한다.
class SupportPatchMemory {
 public:
  void Reset();
  void SyncLayout(const HeightMap& layout);
  // stamp_sec: 접촉 관측 시각(초). ApplyTo의 수명 판정 기준이 된다.
  void Observe(const std::array<Eigen::Vector3d, 4>& feet,
               const std::array<bool, 4>& contacts, double half_width,
               double stamp_sec = 0.0, double foot_radius = kDefaultFootRadius);
  // now_sec − 기록 시각 > max_age_sec인 셀은 건너뛴다. 기본값은 무제한(기존 동작).
  int ApplyTo(HeightMap* map, double now_sec = 0.0,
              double max_age_sec = std::numeric_limits<double>::infinity()) const;

 private:
  std::optional<HeightMap> memory_;
  Eigen::MatrixXd stamps_;
  // 재배치된 셀 중심이 아니라 접촉을 기록한 당시의 지도 좌표를 유지한다.
  Eigen::MatrixXd observed_x_;
  Eigen::MatrixXd observed_y_;
};
}  // namespace b2_terrain_planner
