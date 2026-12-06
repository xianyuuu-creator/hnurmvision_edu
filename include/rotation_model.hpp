#pragma once
// 旋转装甲板整车运动学模型（统一车辆相位；整车平移与旋转解耦）。
//
// 坐标口径：本模型只吃**中心补偿后的车体系坐标**（观测位置 − 车辆中心
// 估计；补偿由第四讲的车辆中心 KF 完成，整车平移不进旋转状态）。圆拟合
// 估计的是车体系内的残余圆心（应≈0）与半径，不再拟合世界圆心——运动
// 中的世界圆心会污染圆心与相位估计。
//
// 模型：板 i 位置 p_i = c + R·u(θ + i·2π/N)，u(φ) = (cos φ, sin φ, 0)，
//       c 为残余圆心（≈0）。车辆相位 θ(t) = θ0 + ω·(t−t0) + ½α·(t−t0)²
//       （α 岭回归约束，数据不足时趋 0）。观测位置角 φ_obs 与相位关系：
//         θ_obs = φ_obs − k·2π/N，k 取使 |wrap(θ_obs − θ_pred)| 最小者
//       （换板只更新槽位，不切断相位链）。
//
// 估计流程（refit_frame 每帧一次全量 refit；同帧多板共享时间戳，只做
// 一次槽位关联/拟合/门控，逐板重复拟合会推动圆心与权重计数漂移）：
//   1) 圆拟合（残余圆心）：法线种子（c = p − R·u(yaw) 中位数，yaw 为板
//      外法线角）+ 高斯牛顿精化；种子一致性自举权重剔除异簇/假检测
//      （距种子圆 >0.06 m 或距圆心 <R/2 置 0）；r 带先验（首次强先验锚定
//      设备参数 0.21 m，之后弱先验）；残余圆心受 kResidualCenterMax 上界
//      约束（补偿失配/异目标数据拒收）。
//   2) 槽位关联：链式预测 θ_pred = θ_prev + ω·Δt（未收敛时用 yaw 速率
//      中位数引导）；断链判据 = 预测不确定度达到槽位歧义门限；样本权重 =
//      关联置信度 × 距离不确定度 × 法线一致性，外加圆一致性门（0.1 m）。
//   3) ω/α 回归：加权最小二乘 + 鲁棒重加权 + 硬拒（|r|>4σ 置 0）+ 留一法
//      前向验证。
//   4) 输出：theta_at(t) 由持久锚点外推（跨 refit 连续，无 ±π/2 跳变）；
//      predict_ok 外推上界：TRACKING 期 = 不确定度推导的 hold_s_；
//      COASTING 期（距最近被接受样本 > kCoastEnterS，短时漏检）=
//      kCoastHoldMax，超过才过期停用（开火由 aim_sigma 置信门控）。
//
#include "types.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <vector>

#include <Eigen/Core>

namespace training {
namespace rotation {

// ---- 窗口与拟合门限 ----
constexpr std::size_t kMaxWindow = 60;  // 样本数（稀疏检测下 ≈10 s，多圈覆盖）
constexpr std::size_t kSeedSamples = 20;  // 法线种子样本数（最近 20 条）
constexpr double kCircleGate = 0.10;  // m，关联圆一致性门（≈12σ_pos）
constexpr std::size_t kMinSamples = 8;  // 回归所需可靠样本下限
// 圆心/半径可观测所需弧长：有 r 先验 + 法线种子后短弧仍可定圆心；
// 0.7 rad 在稀疏检测下 ~2 s 可达（1.0 需 5~6 s）。
constexpr double kWindowArc = 0.7;
constexpr double kMinArc = 0.5;         // rad，ω 回归所需统一相位跨度
// 断链判定的时间缺口：预测不确定度达到槽位歧义门限前不断链，
// (σ_ω+漂移先验)·gap ≤ kPhaseTol−kAssocSigma，上下限如下。
constexpr double kChainGap = 0.5;       // s，最小
constexpr double kChainGapHardMax = 3.0; // s，最大
constexpr double kAssocGate = 0.35;     // rad，槽位关联残差超过即判不可靠
constexpr double kAssocSigma = 0.12;    // rad，关联置信度权重尺度
constexpr double kNormalSigma = 0.25;   // rad，法线一致性软约束尺度
constexpr double kNormalReject = 0.8;   // rad，法线与位置角差超过即拒（假检测）
constexpr double kChainWeightMin = 0.3; // 权重达到它才可作链式预测锚点
constexpr double kMaxExpectedOmega = 3.0;  // rad/s，|ω| 物理上限
constexpr double kMaxOmegaSigma = 0.15;  // rad/s，σ_ω 超过即不可信
constexpr double kMaxAlpha = 1.0;       // rad/s²，|α| 物理上限
constexpr double kAlphaPrior = 0.3;     // rad/s²，α 岭回归先验
constexpr double kRobustSigma = 2.5;    // 鲁棒重加权：|r| > kRobustSigma·σ 按比例降权
constexpr double kMaxResidual = 0.025;  // m，圆拟合几何残差 RMS 门
constexpr double kRadiusMin = 0.08;     // m
constexpr double kRadiusMax = 0.50;     // m
// 标准小装甲板半径（设备参数，m）：圆拟合种子/半径先验与上层反解中心
// 的默认安装几何共用。反解中心不得使用圆拟合的半径估计——拟合半径与
// 补偿中心会互相锁定成漂移环（半径低估 → 反解中心偏向板侧 → 圆门剔除
// 远侧样本 → 半径更低），固定设备半径打断该环。
constexpr double kDefaultRadius = 0.21;  // m
// 反解中心时安装几何水平模长相对 kDefaultRadius 的允许偏差：超出即视为
// 几何被错误原点锚定（q≈0 退化），回退默认先验。
constexpr double kGeomRadiusTol = 0.06;  // m
// 车体系残余圆心范数上界：输入已做中心补偿（残余圆心应≈0），超过即补偿
// 失配/异目标数据，拒收（原世界系 kCenterRangeMin/Max 随解耦删除）。
constexpr double kResidualCenterMax = 0.6;  // m
constexpr double kMaxCenterStep = 0.03; // m，圆心每次拟合的最大平滑步长（稳态）
constexpr double kMaxRadiusStep = 0.02; // m，半径每次拟合的最大平滑步长
// 门控拟合与当前估计差超过它 = 目标切换/初始收敛：直接采用（平滑步长
// 只防窗口更新的小幅跳变，不拖慢初始收敛）。
// 拟合与当前估计差超过它视为换靶/初始收敛，直接采纳；否则限步长平滑。
constexpr double kCenterReinitJump = 1.0;  // m
// REINITIALIZING 触发：样本持续到达但没有一条被接受（持续失配）的时长。
// 无数据不触发（COASTING）；单帧离群/单块板关联失败不会积累到此条件。
constexpr double kReanchorMismatchS = 1.2;  // s
// COASTING 进入：距最近一次被接受样本的时长。
constexpr double kCoastEnterS = 0.4;        // s
// COASTING 外推上限：短时漏检期间模型继续输出预测（开火由 aim_sigma
// 置信门控），超过后 predict_ok 过期、上层退回 CA。
constexpr double kCoastHoldMax = 3.0;       // s
constexpr double kHardRejectSigma = 4.0;   // 回归硬拒：|r| > 4σ 置 0 再拟合
// 连续时间估计先验权重：GN 代价中向"上一帧已接受估计"加 Tikhonov 项
// λ·(‖C−C_prev‖²+(r−r_prev)²)。部分弧上 (Cx,r) 弱可观测，无先验时 GN
// 会滑向"大圆套短弧"的退化解（实测 r=1.23、rms 却只 0.014，数据本身
// 分辨不了）；先验把漂移钉在上一估计附近，数据充分时仍能逐步跟随真实
// 变化（收敛率 ≈ 数据权重/(数据权重+λ)，约 40/43 每轮）。
// 半径先验权重：(Cx,r) 弱方向近似平坦，先验钉住谷底漂移并锚定设备
// 参数 kDefaultRadius（半径是设备常数，不随数据漂移）。
constexpr double kCenterPriorWeight = 8.0;
constexpr double kPhaseTol = 0.35;      // rad，槽位关联歧义门限（≈0.9·π/N，N=4）
constexpr double kOmegaDriftPrior = 0.1;// rad/s，未建模角速度漂移先验
// 未收敛期引导 ω（yaw 速率中位数，比真值低 ~22%）的偏差尺度：
// 纳入关联置信度（槽位选择仍正确），收敛后该项为 0。
constexpr double kGuideBiasOmega = 0.3;  // rad/s
constexpr double kHoldMax = 1.0;        // s，TRACKING 期模型外推硬上限（不确定度上界）
constexpr double kForwardSigma = 3.0;   // 前向预测验证的 σ 倍数

class Model {
 public:
  Model() = default;

  // 板数 N 由车辆模型配置读入。
  void set_plate_count(int n) { plate_count_ = n > 0 ? n : 4; }
  int plate_count() const { return plate_count_; }

  // 本帧的每一条观测都入窗一次（任意板；不拟合——槽位关联与全量 refit
  // 由本帧全部观测入窗后统一调用 refit_frame() 执行，同帧多板共享时间
  // 戳、只做一次关联/拟合/门控，不被当成多个独立时间样本）。
  // x/y/z 为**中心补偿后的车体系坐标**（观测位置 − 车辆中心估计；整车
  // 平移由上层车辆中心 KF 移除，不进入旋转状态）。
  // yaw 是板外法线水平朝向角，仅作观测真伪软约束，不参与 ω 回归。
  void add(double x, double y, double z, double yaw, TimePoint t) {
    if (!has_t0_) {
      t0_ = t;
      has_t0_ = true;
    }
    window_.push_back(Sample{x, y, z, yaw, dt_seconds(t, t0_), 0.0, 0.0,
                             0.0, 0.0, false, false, -1, cur_frame_});
    while (window_.size() > kMaxWindow) window_.pop_front();
  }

  // 本帧观测全部入窗后调用一次：统一槽位关联 + 一次全量 refit。返回
  // 本帧每条观测（按 add 顺序）被接受的物理板槽位（0..N−1；未接受
  // −1），供上层按物理板身份维护每板安装几何等参数。
  std::vector<int> refit_frame() {
    refit();
    const std::size_t n = window_.size();
    std::vector<int> slots;
    slots.reserve(n);
    for (std::size_t k = 0; k < n; ++k) {
      const Sample& smp = window_[k];
      if (smp.frame != cur_frame_) continue;  // 已被窗口上限挤出
      const bool accepted = smp.assigned && smp.weight >= kChainWeightMin &&
                            smp.slot >= 0 && smp.slot < 8;
      slots.push_back(accepted ? smp.slot : -1);
    }
    ++cur_frame_;
    return slots;
  }

  // 换靶/重置代际计数（每发生一次槽位重锚定或 reset 加 1）：上层据此
  // 清空随物理板身份绑定的参数（安装几何等）。
  int generation() const { return generation_; }

  // 补偿坐标系平移：上层车辆中心 KF 初始化/重置导致补偿中心跳变时，
  // 把已存样本（车体系坐标）与上一估计圆心整体平移进新坐标系——避免
  // 窗口内新旧坐标系样本混簇污染圆拟合/槽位关联（相位 θ 是旋转相位，
  // 不随坐标系平移变化，不动）。
  void shift_samples(const Eigen::Vector3d& delta) {
    for (Sample& smp : window_) {
      smp.x += delta.x();
      smp.y += delta.y();
      smp.z += delta.z();
    }
    center_ += delta;  // 上一估计随坐标系平移：平滑步长/先验不受跳变冲击
  }

  // 最近一次 refit 的全部门限是否通过。
  bool valid() const { return valid_; }
  // 最近一次 refit 的失败原因（诊断用）。
  int fail_reason() const { return fail_reason_; }
  // 最近一次 add 的观测是否被接受为可靠样本（可信度状态机的证据）。
  bool accepted_last_add() const { return accepted_last_add_; }

  // 生命周期诊断：距最近一次被接受样本的时长（s）；COASTING 判据。
  double data_age_s(TimePoint now) const {
    if (last_accept_t_s_ < 0.0) return 1e9;
    return dt_seconds(now, t0_) - last_accept_t_s_;
  }
  // 重新初始化诊断：最近一次重锚原因与累计次数。
  enum class ReanchorReason { NONE, MISMATCH };
  ReanchorReason last_reanchor_reason() const { return last_reanchor_reason_; }
  int reanchor_count() const { return reanchor_count_; }


  // 此刻是否仍可用该模型做有界预测（valid + 外推有效期）。TRACKING 期
  // 上界 = 不确定度推导的 hold_s_；COASTING 期（距最近被接受样本超过
  // kCoastEnterS）上界 = kCoastHoldMax——短时漏检继续输出全板预测，
  // 开火置信由 aim_sigma 门控，恢复后按持久锚点重新关联。
  bool predict_ok(TimePoint now) const {
    if (!valid_ || !has_theta_) return false;
    const double dt = dt_seconds(now, last_rel_tp_);
    if (!(dt >= -1e-3)) return false;
    const double data_age =
        last_accept_t_s_ >= 0.0 ? dt_seconds(now, t0_) - last_accept_t_s_ : 0.0;
    // TRACKING 期外推下限 = kCoastEnterS：hold_s_ 由不确定度推导，σ_θ
    // 大时（初收敛/重锚恢复期）tol 触底 0.05、hold_s_ 可低至 ~0.2s——
    // 比 COASTING 进入线（0.4s）还短。短时漏检（旋转中板朝向过渡期的
    // 0.2–0.4s 空档）会在滑行保护生效前就把 predict_ok 打穿：rm_ready
    // 瞬时失效 → 整车预测消失、退化为单板 CA 预测、旋转开火停止，恢复
    // 需重新进入确认（"偶尔停火→自动恢复"）。下限与滑行线对齐后，
    // 0.4s 内短时漏检一律由滑行口径保护；开火置信仍由 aim_sigma 门控
    // （σ 随无观测时间增长），长期失联由 kCoastHoldMax 正常过期。
    const double bound =
        (data_age > kCoastEnterS) ? kCoastHoldMax
                                  : std::max(hold_s_, kCoastEnterS);
    return dt <= bound;
  }
  double hold_seconds() const { return hold_s_; }

  // 车体系残余圆心（输入已中心补偿，此值应≈0；世界圆心由上层车辆中心
  // KF 给出，本模型不再估计/输出世界圆心）。
  Eigen::Vector3d center() const { return center_; }
  double radius() const { return radius_; }
  double omega() const { return omega_; }
  double alpha() const { return alpha_; }
  double omega_sigma() const { return omega_sigma_; }
  double theta_sigma() const { return theta_sigma_; }
  double center_sigma() const { return center_sigma_; }
  double radius_sigma() const { return radius_sigma_; }
  double residual_rms() const { return residual_rms_; }
  // 物理板 s 的高度偏移（m，相对车辆中心 z；未估计过为 0）。物理板
  // 身份 = 槽位 s（板在 θ+s·2π/N 处），换板不改变各板的高度。
  double z_offset(int s) const {
    return (s >= 0 && s < 8 && has_z_[s]) ? z_off_[s] : 0.0;
  }

  // 统一车辆相位（持久锚点外推，跨 refit 连续）。
  double theta_now() const { return theta_ref_; }

  // 相位/圆心对应的参考时刻（最近可靠样本），供上层统一时间基准。
  TimePoint ref_time() const { return last_rel_tp_; }

  // 任意时刻的相位：θ(t) = θ_ref + ω·Δt + ½α·Δt²。
  double theta_at(TimePoint now) const {
    if (!has_theta_) return 0.0;
    return theta_at_seconds(dt_seconds(now, last_rel_tp_));
  }
  double theta_at_seconds(double dt) const {
    return theta_ref_ + omega_ * dt + 0.5 * alpha_ * dt * dt;
  }

  void reset() {
    window_.clear();
    has_t0_ = false;
    t0_ = TimePoint{};
    valid_ = false;
    center_ = Eigen::Vector3d::Zero();
    radius_ = kDefaultRadius;
    theta_ref_ = 0.0;
    t_ref_s_ = 0.0;
    last_rel_tp_ = TimePoint{};
    omega_ = 0.0;
    alpha_ = 0.0;
    omega_sigma_ = 1e9;
    theta_sigma_ = 1e9;
    alpha_sigma_ = 1e9;
    center_sigma_ = 1e9;
    radius_sigma_ = 1e9;
    residual_rms_ = 0.0;
    hold_s_ = 0.0;
    has_center_ = false;
    has_theta_ = false;
    accepted_last_add_ = false;
    last_accept_t_s_ = -1.0;
    last_reanchor_reason_ = ReanchorReason::NONE;
    reanchor_count_ = 0;
    last_valid_tp_ = TimePoint{};
    for (int s = 0; s < 8; ++s) {
      z_off_[s] = 0.0;
      has_z_[s] = false;
    }
    ++generation_;
  }

 private:
  struct Sample {
    double x, y, z;
    double yaw;
    double t_s;
    double theta;        // 统一车辆相位（关联后赋值，一次赋值不再改）
    double weight;       // 合成权重（每轮 refit 重算）
    double gap_s;        // 与上一个可靠样本的时间差（赋值时确定）
    double assoc_resid;  // 关联残差（赋值时确定，诊断用）
    bool assigned;
    bool seg_break;      // 本样本相对上一可靠样本断链（gap > kChainGap）
    int slot = -1;       // 所属物理板槽位（赋值时确定，与高度偏移关联）
    std::uint32_t frame = 0;  // 所属观测帧（同帧样本统一一次 refit）
  };

  static double dt_seconds(TimePoint newer, TimePoint older) {
    return std::chrono::duration<double>(newer - older).count();
  }

  static double wrap_pi(double a) { return std::remainder(a, 2.0 * kPi); }

  // 合成权重：槽位关联置信度（残差高斯，σ 随预测时间差增长）×
  // PnP 位置不确定度（∝距离，3 m 处归一）× 法线一致性（软约束）。
  static double base_weight(const Sample& s, double slot_resid, double range,
                            double phi, double assoc_sigma) {
    if (std::abs(slot_resid) > kAssocGate) return 0.0;  // 无法唯一关联
    const double w_slot =
        std::exp(-0.5 * std::pow(slot_resid / assoc_sigma, 2));
    const double w_unc = std::clamp(9.0 / (range * range), 0.25, 1.0);
    const double w_norm =
        std::abs(wrap_pi(s.yaw - phi)) <= kNormalReject
            ? std::exp(-0.5 * std::pow(wrap_pi(s.yaw - phi) / kNormalSigma, 2))
            : 0.0;
    if (w_norm <= 1e-6) return 0.0;
    return w_slot * w_unc * w_norm;
  }

  void refit_body() {
    // 有效性锁存：valid_ 只在 reset()/重锚/换靶时清除；单次 refit 失败
    // （如断链重启后可靠样本不足、回归门控暂拒）不清除——预测可用性由
    // predict_ok 时界统一判定，避免恢复期有效模型被单帧拟合失败推翻。
    fail_reason_ = 0;
    accepted_last_add_ = false;
    const std::size_t n = window_.size();

    // 重新初始化（REINITIALIZING）只由"持续失配"触发：样本持续到达但
    // 连续被拒（关联/圆拟合/门控全拒）的 streak 跨度超过
    // kReanchorMismatchS——真实运动变化（换车/圆心变化/转向）都表现为
    // 持续失配。窗口域计数天然区分无数据与拒收流：全丢（COASTING）期间
    // 无新样本，恢复后的第一条样本即使距上一接受样本 2 s，只要上一
    // 样本是被接受的，streak 长度 1、跨度 0，不触发；单帧离群/单块板
    // 关联失败同样不积累。旧实现用"距上次有效拟合 >1.5s"或"窗口最新
    // 样本与上次接受样本的时间差"判重锚，无数据恢复与拒收流都会被清空
    // 相位/槽位/几何——这是预测框整体消失与重复初始化的根因。
    double reject_span = 0.0;
    for (std::size_t k = n; k-- > 0;) {
      if (window_[k].weight >= kChainWeightMin) break;
      if (k < n - 1) reject_span = window_.back().t_s - window_[k].t_s;
    }
    if (has_theta_ && reject_span > kReanchorMismatchS) {
      has_theta_ = false;
      theta_ref_ = 0.0;
      t_ref_s_ = 0.0;
      omega_ = 0.0;
      alpha_ = 0.0;
      omega_sigma_ = 1e9;
      theta_sigma_ = 1e9;
      alpha_sigma_ = 1e9;
      hold_s_ = 0.0;
      valid_ = false;  // 模型状态已清空，锁存同步失效（INITIALIZING）
      ++generation_;  // 换靶：物理板身份作废，上层清空随板参数。
      last_reanchor_reason_ = ReanchorReason::MISMATCH;
      ++reanchor_count_;
      // 换靶：每板高度偏移随物理板身份作废。
      for (int s = 0; s < 8; ++s) {
        z_off_[s] = 0.0;
        has_z_[s] = false;
      }
      for (Sample& smp : window_) {
        smp.assigned = false;
        smp.theta = 0.0;
        smp.weight = 0.0;
        smp.seg_break = false;
      }
    }

    // ---- 1) 圆拟合（位置几何，与槽位无关）----
    //     法线种子 + 高斯牛顿精化；种子一致性自举权重剔除异簇/假检测。
    bool circle_ok = false;
    double rms = 1e9;
    if (n >= 3) {
      std::vector<double> wc(n, 1.0);
      double cx = 0.0, cy = 0.0, cr = 0.0;
      double a11 = 0.0, a22 = 0.0, a33 = 0.0;
      bool geometric_fit_ok = false;
      for (int irls = 0; irls < 2; ++irls) {
        // 播种：首轮 = 法线种子（Kåsa 在短弧上偏向镜像分支，已移除）；
        // 后续轮 = 上一轮 GN 结果热启动。
        if (irls == 0) {
          // 法线种子：p = C + R·u(yaw) ⇒ C = p − R·u(yaw)，中位数稳健；
          // 直接由当前观测估计圆心，天然落在正确分支。
          // 只用最近 kSeedSamples 条：换靶后新簇更快占多数。
          const std::size_t seed_n = std::min<std::size_t>(n, kSeedSamples);
          std::vector<double> cxs, cys;
          cxs.reserve(seed_n); cys.reserve(seed_n);
          for (std::size_t k = n - seed_n; k < n; ++k) {
            cxs.push_back(window_[k].x - kDefaultRadius * std::cos(window_[k].yaw));
            cys.push_back(window_[k].y - kDefaultRadius * std::sin(window_[k].yaw));
          }
          std::sort(cxs.begin(), cxs.end());
          std::sort(cys.begin(), cys.end());
          cx = cxs[cxs.size() / 2];
          cy = cys[cys.size() / 2];
          cr = has_center_ ? radius_ : kDefaultRadius;
          // 种子一致性自举权重：全 1 起步时混簇数据的第一次拟合会把
          // 残差尺度撑大、重加权失效；距种子圆过远的样本直接 0 权重。
          for (std::size_t k = 0; k < n; ++k) {
            const double dist =
                std::hypot(window_[k].x - cx, window_[k].y - cy);
            const double d = std::abs(dist - cr);
            // 距种子圆 >0.06 m（≈7σ_pos）或距圆心 <r/2 的点不可能是
            // 圆周上的板，置 0。
            wc[k] = (d <= 0.06 && dist >= 0.5 * cr) ? 1.0 : 0.0;
          }
        }
        // irls > 0：沿用上一轮 GN 结果（cx/cy/cr 不变）。
        // 加权高斯牛顿几何精化（阻尼）：min Σ w·(‖p−C‖−r)²。
        double jt_j[3][3] = {}, jt_e[3] = {};
        for (int iter = 0; iter < 5; ++iter) {
          for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) jt_j[i][j] = 0.0;
          for (int i = 0; i < 3; ++i) jt_e[i] = 0.0;
          for (std::size_t k = 0; k < n; ++k) {
            if (wc[k] <= 0.0) continue;
            const double dx = window_[k].x - cx;
            const double dy = window_[k].y - cy;
            const double d = std::sqrt(dx * dx + dy * dy);
            if (d < 1e-6) continue;
            const double e = d - cr;
            const double gx = -dx / d, gy = -dy / d, gr = -1.0;
            jt_j[0][0] += wc[k] * gx * gx; jt_j[0][1] += wc[k] * gx * gy;
            jt_j[0][2] += wc[k] * gx * gr;
            jt_j[1][1] += wc[k] * gy * gy; jt_j[1][2] += wc[k] * gy * gr;
            jt_j[2][2] += wc[k] * gr * gr;
            jt_e[0] += wc[k] * gx * e; jt_e[1] += wc[k] * gy * e;
            jt_e[2] += wc[k] * gr * e;
          }
          jt_j[1][0] = jt_j[0][1]; jt_j[2][0] = jt_j[0][2]; jt_j[2][1] = jt_j[1][2];
          // 半径先验：始终锚定设备参数 kDefaultRadius（半径是设备常数，
          // 平移-旋转解耦后圆拟合不再需要从数据辨识半径；弱先验防止
          // 短弧上 (Cx,r) 谷底退化把 r 拖离设备值——r 低估会经命中预测
          // 直接变成系统瞄准偏差）。
          const double r_prior_w = kCenterPriorWeight;
          const double r_prior_target = kDefaultRadius;
          jt_e[2] += r_prior_w * (cr - r_prior_target);
          jt_j[2][2] += r_prior_w;
          // Cx/Cy 不加先验：连续性由"采纳 vs 限步长平滑"承担，换靶时
          // 先验会把拟合拖在中间态导致圆心卡死。
          // 阻尼只保证数值良态。
          const double damp =
              1e-4 * (jt_j[0][0] + jt_j[1][1] + jt_j[2][2]) / 3.0;
          jt_j[0][0] += damp;
          jt_j[1][1] += damp;
          jt_j[2][2] += damp;
          const double det =
              jt_j[0][0] * (jt_j[1][1] * jt_j[2][2] - jt_j[1][2] * jt_j[1][2]) -
              jt_j[0][1] * (jt_j[0][1] * jt_j[2][2] - jt_j[1][2] * jt_j[0][2]) +
              jt_j[0][2] * (jt_j[0][1] * jt_j[1][2] - jt_j[1][1] * jt_j[0][2]);
          if (std::abs(det) < 1e-12) { fail_reason_ = 23; break; }
          a11 = (jt_j[1][1] * jt_j[2][2] - jt_j[1][2] * jt_j[1][2]) / det;
          const double a12 =
              (jt_j[0][2] * jt_j[1][2] - jt_j[0][1] * jt_j[2][2]) / det;
          const double a13 =
              (jt_j[0][1] * jt_j[1][2] - jt_j[0][2] * jt_j[1][1]) / det;
          a22 = (jt_j[0][0] * jt_j[2][2] - jt_j[0][2] * jt_j[0][2]) / det;
          const double a23 =
              (jt_j[0][2] * jt_j[0][1] - jt_j[0][0] * jt_j[1][2]) / det;
          a33 = (jt_j[0][0] * jt_j[1][1] - jt_j[0][1] * jt_j[0][1]) / det;
          const double dx0 = -(a11 * jt_e[0] + a12 * jt_e[1] + a13 * jt_e[2]);
          const double dy0 = -(a12 * jt_e[0] + a22 * jt_e[1] + a23 * jt_e[2]);
          const double dr0 = -(a13 * jt_e[0] + a23 * jt_e[1] + a33 * jt_e[2]);
          cx += dx0; cy += dy0; cr += dr0;
          if (dx0 * dx0 + dy0 * dy0 + dr0 * dr0 < 1e-14) break;
        }
        geometric_fit_ok = true;
        // 自举权重固定，不再做 MAD 重加权（会等效于弧段变窄、拟合沿
        // (Cx,r) 谷底漂移）。
      }
      if (geometric_fit_ok) {
        // 加权残差 RMS（门控与不确定度都用鲁棒权重）。
        double cz = 0.0, w_sum = 0.0;
        for (std::size_t k = 0; k < n; ++k) {
          cz += wc[k] * window_[k].z;
          w_sum += wc[k];
        }
        if (!(w_sum >= 3.0)) { fail_reason_ = 25; return; }
        if (has_center_) {  // z 同样向上一估计正则化
          cz = (cz + kCenterPriorWeight * center_.z()) /
               (w_sum + kCenterPriorWeight);
        } else {
          cz /= w_sum;
        }
        double sum2 = 0.0;
        std::vector<double> spread;
        spread.reserve(n);
        bool has_spread = false;
        for (std::size_t k = 0; k < n; ++k) {
          if (wc[k] < 0.5) continue;
          const double dx = window_[k].x - cx;
          const double dy = window_[k].y - cy;
          const double dr = std::sqrt(dx * dx + dy * dy) - cr;
          // 圆拟合残差只算水平分量：各板高度可能不同（高低板），z 残差
          // 由"每板高度偏移"单独估计，不能混进圆拟合门控（会把高低板
          // 的 z 差误判为拟合失败）。
          sum2 += wc[k] * dr * dr;
          const double raw = std::atan2(dy, dx);
          if (!has_spread) {
            spread.push_back(raw);
            has_spread = true;
          } else {
            spread.push_back(raw + 2.0 * kPi * std::round(
                (spread.back() - raw) / (2.0 * kPi)));
          }
        }
        rms = std::sqrt(sum2 / w_sum);
        const double center_range = std::sqrt(cx * cx + cy * cy + cz * cz);
        if (cr < kRadiusMin || cr > kRadiusMax) fail_reason_ = 26;
        else if (center_range > kResidualCenterMax) fail_reason_ = 27;
        else if (rms > kMaxResidual) fail_reason_ = 28;
        if (cr >= kRadiusMin && cr <= kRadiusMax &&
            center_range <= kResidualCenterMax && rms <= kMaxResidual) {
          // 窗口弧长门（只算鲁棒权重内的样本）：不足 kWindowArc 时 C/r
          // 不可信（部分弧拟合偏差）。
          double a_min = spread.front(), a_max = spread.front();
          for (double v : spread) {
            a_min = std::min(a_min, v);
            a_max = std::max(a_max, v);
          }
          if (a_max - a_min < kWindowArc) fail_reason_ = 29;
          if (a_max - a_min >= kWindowArc) {
            // 连续时间估计：换靶/初始收敛直接采用；否则限步长平滑。
            const Eigen::Vector3d fit_center(cx, cy, cz);
            if (!has_center_ ||
                (fit_center - center_).norm() > kCenterReinitJump) {
              center_ = fit_center;
              radius_ = cr;
              has_center_ = true;
            } else {
              Eigen::Vector3d d = fit_center - center_;
              const double dn = d.norm();
              if (dn > kMaxCenterStep) d *= kMaxCenterStep / dn;
              center_ += d;
              radius_ += std::clamp(cr - radius_, -kMaxRadiusStep,
                                    kMaxRadiusStep);
            }
            // 拟合不确定度（阻尼 JᵀJ 逆的对角元 × 残差方差，近似）。
            const double var = rms * rms;
            center_sigma_ = std::sqrt(var * std::max(a11, a22));
            radius_sigma_ = std::sqrt(var * a33);
            residual_rms_ = rms;
            circle_ok = true;
          }
        }
      }
    }

    // ---- 2) 槽位关联（预测式，统一车辆相位）----
    //     新样本按链式预测选槽位 k：θ_obs = φ_obs − k·2π/N。未收敛时用
    //     yaw 速率中位数引导预测（偏差 ~22% 仍足够选槽位，但只用于
    //     引导、不进 ω 回归）。
    double omega_guide = 0.0;
    if (!has_theta_) {
      std::vector<double> rates;
      for (std::size_t k = 1; k < n; ++k) {
        const double dt_s = window_[k].t_s - window_[k - 1].t_s;
        if (!(dt_s > 1e-6)) continue;
        const double dyaw =
            std::remainder(window_[k].yaw - window_[k - 1].yaw, 2.0 * kPi);
        const double rate = dyaw / dt_s;
        if (std::abs(rate) <= kMaxExpectedOmega) rates.push_back(rate);
      }
      if (!rates.empty()) {
        std::sort(rates.begin(), rates.end());
        omega_guide = rates[rates.size() / 2];
      }
    }
    const double omega_pred = has_theta_ ? omega_ : omega_guide;
    // 关联置信度尺度：模型收敛前用漂移先验（0.1 rad/s），不用尚未收敛的
    // σ_ω（会虚高置信度）。
    const double omega_sigma_eff = has_theta_ ? omega_sigma_ : kOmegaDriftPrior;
    // 断链判定的时间缺口：预测不确定度达到槽位歧义门限前不断链。
    const double gap_break_s = std::clamp(
        (kPhaseTol - kAssocSigma) / (omega_sigma_eff + kOmegaDriftPrior),
        kChainGap, kChainGapHardMax);
    const double slot_step = 2.0 * kPi / plate_count_;
    double last_good_t = 0.0, last_good_theta = 0.0;
    bool has_last_good = false;
    for (std::size_t k = 0; k < n; ++k) {
      Sample& smp = window_[k];
      if (smp.assigned) {
        // 已赋值：权重随当前圆心/法线重算，槽位残差保持赋值时的值；
        // 槽位首次赋值后固定（旧样本缺失时按同一公式补算）。
        if (smp.slot < 0) {
          const double phi0 =
              std::atan2(smp.y - center_.y(), smp.x - center_.x());
          const int n_plates = plate_count_;
          smp.slot =
              ((static_cast<int>(std::lround(
                    wrap_pi(phi0 - smp.theta) * n_plates / (2.0 * kPi))) %
                n_plates) +
               n_plates) %
              n_plates;
        }
        if (has_center_) {
          const double range =
              std::sqrt(smp.x * smp.x + smp.y * smp.y + smp.z * smp.z);
          const double phi =
              std::atan2(smp.y - center_.y(), smp.x - center_.x());
          const double assoc_sigma = std::sqrt(
              kAssocSigma * kAssocSigma +
              std::pow(omega_sigma_eff * smp.gap_s, 2) +
              std::pow((has_theta_ ? 0.0 : kGuideBiasOmega) * smp.gap_s, 2));
          smp.weight = base_weight(smp, smp.assoc_resid, range, phi,
                                   assoc_sigma);
          // 圆一致性门：异簇样本即使槽位链式自洽也不得进入回归。
          const double circle_res =
              std::abs(std::hypot(smp.x - center_.x(), smp.y - center_.y()) -
                       radius_);
          if (circle_res > kCircleGate) smp.weight = 0.0;
        } else {
          smp.weight = 0.0;
        }
      } else {
        // 新样本：链式预测（gap ≤ kChainGap）或持久锚点预测（断链）。
        smp.weight = 0.0;
        if (has_center_) {
          const double range =
              std::sqrt(smp.x * smp.x + smp.y * smp.y + smp.z * smp.z);
          const double phi =
              std::atan2(smp.y - center_.y(), smp.x - center_.x());
          double gap_s = has_last_good ? smp.t_s - last_good_t : 0.0;
          double pred_theta = phi;
          if (has_last_good && gap_s <= gap_break_s) {
            // 预测不确定度尚在槽位歧义门限内：链式预测，相位链不断。
            pred_theta = last_good_theta + omega_pred * gap_s;  // 链式
          } else if (has_theta_) {
            // 断链：用持久锚点预测延续统一相位基准；
            // 无模型时 k=0 锚定新段（段内连续，斜率有效，基准任意）。
            gap_s = smp.t_s - t_ref_s_;
            pred_theta = theta_ref_ + omega_ * gap_s;
          }
          const double k_round = std::round((phi - pred_theta) / slot_step);
          smp.theta = phi - k_round * slot_step;
          smp.assoc_resid = wrap_pi(smp.theta - pred_theta);
          smp.gap_s = gap_s;
          smp.seg_break = has_last_good && gap_s > gap_break_s;
          smp.assigned = true;
          // 物理板槽位（规范化到 [0, N)）：槽位即物理板身份，与相位
          // 无关——换板只改变"哪块板朝向枪口"，不改变各板的高度偏移。
          const int n_plates = plate_count_;
          smp.slot = ((static_cast<int>(std::lround(k_round)) % n_plates) +
                      n_plates) % n_plates;
          const double assoc_sigma = std::sqrt(
              kAssocSigma * kAssocSigma +
              std::pow(omega_sigma_eff * gap_s, 2) +
              std::pow((has_theta_ ? 0.0 : kGuideBiasOmega) * gap_s, 2));
          double w = base_weight(smp, smp.assoc_resid, range, phi, assoc_sigma);
          // 圆一致性门（同上）。
          const double circle_res =
              std::abs(std::hypot(smp.x - center_.x(), smp.y - center_.y()) -
                       radius_);
          if (circle_res > kCircleGate) w = 0.0;
          if (smp.seg_break && !has_theta_) w *= 0.5;  // 新段锚点：基准未验证
          smp.weight = w;
        }
      }
      if (smp.weight >= kChainWeightMin) {
        last_good_t = smp.t_s;
        last_good_theta = smp.theta;
        has_last_good = true;
      }
    }
    // 帧级接受：本帧任一样本被接受即算帧级接受（同一时间戳多板只构成
    // 一帧证据，不按样本重复计数）。全部被拒则保持上一接受时刻——持续
    // 失配计时的基准。
    accepted_last_add_ = false;
    for (std::size_t k = n; k-- > 0;) {
      if (window_[k].frame != cur_frame_) break;
      if (window_[k].weight >= kChainWeightMin) {
        accepted_last_add_ = true;
        break;
      }
    }
    if (has_last_good) last_accept_t_s_ = last_good_t;

    // ---- 3) 最后一段（最近一次断链之后）的可靠样本集 ----
    std::vector<std::size_t> idx;
    idx.reserve(n);
    std::size_t seg_start = 0;
    for (std::size_t k = 1; k < n; ++k) {
      if (window_[k].seg_break) seg_start = k;
    }
    for (std::size_t k = seg_start; k < n; ++k) {
      if (window_[k].weight >= kChainWeightMin) idx.push_back(k);
    }
    if (idx.size() < kMinSamples) { fail_reason_ = 5; return; }

    // ---- 4) 加权最小二乘：θ = θ0 + ω·τ + ½α·τ²，τ = t − t_anchor ----
    //     α 带岭先验（数据不足时自动趋 0）。
    const double t_anchor = window_[idx.front()].t_s;
    const double span_s = window_[idx.back()].t_s - window_[idx.front()].t_s;
    if (!(span_s > 0.0)) { fail_reason_ = 13; return; }

    auto fit_line = [&](bool exclude_last) -> bool {
      double Nm[3][3] = {}, bv[3] = {};
      double w_sum = 0.0;
      const std::size_t last_i = exclude_last ? idx.size() - 1 : idx.size();
      for (std::size_t j = 0; j < last_i; ++j) {
        const Sample& smp = window_[idx[j]];
        const double tau = smp.t_s - t_anchor;
        const double a0 = 1.0, a1 = tau, a2 = 0.5 * tau * tau;
        const double w = smp.weight;
        w_sum += w;
        Nm[0][0] += w * a0 * a0; Nm[0][1] += w * a0 * a1; Nm[0][2] += w * a0 * a2;
        Nm[1][1] += w * a1 * a1; Nm[1][2] += w * a1 * a2;
        Nm[2][2] += w * a2 * a2;
        bv[0] += w * smp.theta * a0;
        bv[1] += w * smp.theta * a1;
        bv[2] += w * smp.theta * a2;
      }
      Nm[1][0] = Nm[0][1]; Nm[2][0] = Nm[0][2]; Nm[2][1] = Nm[1][2];
      // 岭先验：α 的相位贡献 ½·span²·α 与先验 σ_α=kAlphaPrior 一致。
      Nm[2][2] += w_sum * std::pow(0.5 * span_s * span_s * kAlphaPrior, 2);
      const double det =
          Nm[0][0] * (Nm[1][1] * Nm[2][2] - Nm[1][2] * Nm[1][2]) -
          Nm[0][1] * (Nm[0][1] * Nm[2][2] - Nm[1][2] * Nm[0][2]) +
          Nm[0][2] * (Nm[0][1] * Nm[1][2] - Nm[1][1] * Nm[0][2]);
      if (std::abs(det) < 1e-12) return false;
      const double c11 =
          (Nm[1][1] * Nm[2][2] - Nm[1][2] * Nm[1][2]) / det;
      const double c12 =
          (Nm[0][2] * Nm[1][2] - Nm[0][1] * Nm[2][2]) / det;
      const double c13 =
          (Nm[0][1] * Nm[1][2] - Nm[0][2] * Nm[1][1]) / det;
      const double c22 =
          (Nm[0][0] * Nm[2][2] - Nm[0][2] * Nm[0][2]) / det;
      const double c23 =
          (Nm[0][2] * Nm[0][1] - Nm[0][0] * Nm[1][2]) / det;
      const double c33 =
          (Nm[0][0] * Nm[1][1] - Nm[0][1] * Nm[0][1]) / det;
      const double b0 = c11 * bv[0] + c12 * bv[1] + c13 * bv[2];
      const double b1 = c12 * bv[0] + c22 * bv[1] + c23 * bv[2];
      const double b2 = c13 * bv[0] + c23 * bv[1] + c33 * bv[2];
      double res2 = 0.0, w2 = 0.0;
      for (std::size_t j = 0; j < last_i; ++j) {
        const Sample& smp = window_[idx[j]];
        const double tau = smp.t_s - t_anchor;
        const double r = smp.theta - (b0 + b1 * tau + 0.5 * b2 * tau * tau);
        res2 += smp.weight * r * r;
        w2 += smp.weight;
      }
      if (!(w2 > 1e-9)) return false;
      fit_b0 = b0; fit_b1 = b1; fit_b2 = b2;
      fit_sigma_res = std::sqrt(res2 / w2);
      fit_cov0 = c11; fit_cov1 = c22; fit_cov2 = c33;
      return true;
    };

    if (!fit_line(false)) return;

    // 基线一致性：以持久锚点为准，把已赋值样本的整槽位基准偏移吸收掉。
    if (has_theta_) {
      bool changed = false;
      for (std::size_t k = 0; k < n; ++k) {
        Sample& smp = window_[k];
        if (!smp.assigned) continue;
        const double pred = theta_ref_ + omega_ * (smp.t_s - t_ref_s_);
        const double resid = wrap_pi(smp.theta - pred);
        const double m = std::round(resid / slot_step);
        if (std::abs(m) > 1e-9) {
          smp.theta -= m * slot_step;
          changed = true;
        }
      }
      if (changed && !fit_line(false)) return;
    }

    // 鲁棒重加权（一次）：|r| > kRobustSigma·σ 的样本按 |r|/σ 比例降权。
    {
      bool any = false;
      for (std::size_t j = 0; j < idx.size(); ++j) {
        Sample& smp = window_[idx[j]];
        const double tau = smp.t_s - t_anchor;
        const double r =
            smp.theta - (fit_b0 + fit_b1 * tau + 0.5 * fit_b2 * tau * tau);
        if (std::abs(r) > kRobustSigma * fit_sigma_res) {
          smp.weight *= kRobustSigma * fit_sigma_res / std::abs(r);
          any = true;
        }
      }
      if (any && !fit_line(false)) return;
    }
    // 硬拒：中段高杠杆坏样本一次降权不干净，|r| > 4σ 直接置 0 再拟合。
    {
      bool any = false;
      for (std::size_t j = 0; j < idx.size(); ++j) {
        Sample& smp = window_[idx[j]];
        const double tau = smp.t_s - t_anchor;
        const double r =
            smp.theta - (fit_b0 + fit_b1 * tau + 0.5 * fit_b2 * tau * tau);
        if (std::abs(r) > kHardRejectSigma * fit_sigma_res) {
          smp.weight = 0.0;
          any = true;
        }
      }
      if (any && !fit_line(false)) return;
    }

    // 可靠样本仍须够数（鲁棒降权后），且统一相位跨度足够。
    {
      std::size_t cnt = 0;
      double th_min = 0.0, th_max = 0.0;
      bool first = true;
      for (std::size_t j = 0; j < idx.size(); ++j) {
        if (window_[idx[j]].weight < kChainWeightMin) continue;
        ++cnt;
        if (first) {
          th_min = th_max = window_[idx[j]].theta;
          first = false;
        } else {
          th_min = std::min(th_min, window_[idx[j]].theta);
          th_max = std::max(th_max, window_[idx[j]].theta);
        }
      }
      if (cnt < kMinSamples) { fail_reason_ = 6; return; }
      if (th_max - th_min < kMinArc) { fail_reason_ = 7; return; }
    }

    const double omega = fit_b1;
    const double alpha = fit_b2;
    const double sigma_omega = std::sqrt(fit_cov1 * fit_sigma_res * fit_sigma_res);
    const double sigma_theta = std::sqrt(fit_cov0 * fit_sigma_res * fit_sigma_res);
    const double sigma_alpha = std::sqrt(fit_cov2 * fit_sigma_res * fit_sigma_res);
    if (!std::isfinite(omega) || !std::isfinite(alpha) ||
        !std::isfinite(sigma_omega) || !std::isfinite(sigma_theta)) {
      fail_reason_ = 8;
      return;
    }
    if (std::abs(omega) > kMaxExpectedOmega) { fail_reason_ = 9; return; }
    if (std::abs(alpha) > kMaxAlpha) { fail_reason_ = 10; return; }
    if (sigma_omega > kMaxOmegaSigma) { fail_reason_ = 11; return; }

    // ---- 5) 前向预测验证：留一法检验最近可靠样本 ----
    if (idx.size() >= kMinSamples + 1) {
      const bool loo_ok = fit_line(true);
      const double loo_pred =
          fit_b0 + fit_b1 * (window_[idx.back()].t_s - t_anchor) +
          0.5 * fit_b2 * std::pow(window_[idx.back()].t_s - t_anchor, 2);
      // 容差含留出样本自身的关联噪声。
      const double assoc_sigma_last = std::sqrt(
          kAssocSigma * kAssocSigma +
          std::pow(omega_sigma_eff * window_[idx.back()].gap_s, 2));
      const double loo_tol =
          kForwardSigma * std::hypot(fit_sigma_res, assoc_sigma_last);
      if (!loo_ok ||
          std::abs(window_[idx.back()].theta - loo_pred) > loo_tol) {
        fail_reason_ = 12;
        return;
      }
      // 重新拟合，输出用全量数据。
      if (!fit_line(false)) return;
    }

    // ---- 每块物理板的高度偏移（稳健估计：该槽位可靠样本 (z − center.z)
    //      的中位数，EMA 平滑；随物理板身份（槽位 k）维护，不与相位/当前
    //      朝向板绑定；预测各板位置时使用对应板的高度）----
    {
      double zs[8][60];
      int zs_n[8] = {};
      for (const Sample& smp : window_) {
        if (!smp.assigned || smp.slot < 0 || smp.weight < kChainWeightMin)
          continue;
        const int s = smp.slot;
        if (s >= 8 || zs_n[s] >= 60) continue;
        zs[s][zs_n[s]++] = smp.z - center_.z();
      }
      for (int s = 0; s < plate_count_ && s < 8; ++s) {
        if (zs_n[s] == 0) continue;
        std::sort(zs[s], zs[s] + zs_n[s]);
        const double med = zs[s][zs_n[s] / 2];
        z_off_[s] = has_z_[s] ? 0.7 * z_off_[s] + 0.3 * med : med;
        has_z_[s] = true;
      }
    }

    // ---- 6) 接受：更新持久状态 ----
    //     锚点 = 最近可靠样本（θ 跨 refit 连续）。
    const Sample& last_rel = window_[idx.back()];
    theta_ref_ = fit_b0 + fit_b1 * (last_rel.t_s - t_anchor) +
                 0.5 * fit_b2 * std::pow(last_rel.t_s - t_anchor, 2);
    t_ref_s_ = last_rel.t_s;
    last_rel_tp_ = t0_ + std::chrono::duration_cast<TimePoint::duration>(
                             std::chrono::duration<double>(t_ref_s_));
    omega_ = omega;
    alpha_ = alpha;
    omega_sigma_ = sigma_omega;
    theta_sigma_ = sigma_theta;
    alpha_sigma_ = sigma_alpha;
    has_theta_ = true;
    // 有界外推：相位不确定度增长到槽位歧义门限前的时间即有效期。
    {
      const double tol = std::max(kPhaseTol - kAssocSigma - sigma_theta, 0.05);
      double h = tol / (sigma_omega + kOmegaDriftPrior);
      h = tol / (sigma_omega + kOmegaDriftPrior + 0.5 * sigma_alpha * h);
      // TRACKING 期：不确定度上界（槽位歧义门限前的外推时长）。
      // COASTING 期（无新接受样本）：外推上限延长到 kCoastHoldMax——
      // 短时漏检继续输出全板预测，开火置信由 aim_sigma 门控（σ 随无观测
      // 时间增长），恢复观测后按持久锚点重新关联，不重新初始化。
      const double data_age =
          last_accept_t_s_ >= 0.0 ? window_.back().t_s - last_accept_t_s_ : 0.0;
      hold_s_ = (data_age > kCoastEnterS)
                    ? kCoastHoldMax
                    : std::clamp(h, 0.0, kHoldMax);
    }
    // 有效性锁存：单次 refit 失败不清除，预测可用性由 predict_ok 时界统一判定。
    if (circle_ok) {
      valid_ = true;
      last_valid_tp_ = last_rel_tp_;  // 失效重锚定计时
    }
    refit_updated_ = true;
  }

  // 回归失败但观测被接受的兜底（见 refit 外层的锚点刷新）：被接受的
  // 样本本身是与锚点预测一致的相位观测（关联残差 ≤ 门限），用它刷新
  // 持久锚点（有限增益修正，非推翻）——外推从该样本继续，predict_ok
  // 时界不会因"上一成功拟合锚点过旧"而错误过期，恢复期预测连续不消失。
  void refit() {
    refit_updated_ = false;
    refit_body();
    if (!refit_updated_ && accepted_last_add_ && has_theta_ &&
        !window_.empty()) {
      const Sample& s = window_.back();
      theta_ref_ = s.theta;
      t_ref_s_ = s.t_s;
      last_rel_tp_ = t0_ + std::chrono::duration_cast<TimePoint::duration>(
                               std::chrono::duration<double>(t_ref_s_));
    }
  }

  std::deque<Sample> window_;
  std::uint32_t cur_frame_ = 0;  // 当前观测帧号（refit_frame 后递增）
  bool has_t0_ = false;
  TimePoint t0_{};

  // 持久模型状态（跨 refit 连续）。
  bool valid_ = false;
  int fail_reason_ = 0;
  TimePoint last_valid_tp_{};  // 最近一次成功拟合时刻（失效重锚定计时）
  bool has_center_ = false;
  bool has_theta_ = false;
  bool accepted_last_add_ = false;
  bool refit_updated_ = false;  // 最近一次 refit 是否成功刷新持久状态
  double last_accept_t_s_ = -1.0;  // 最近被接受样本的窗口时刻（t0 起算）
  ReanchorReason last_reanchor_reason_ = ReanchorReason::NONE;
  int reanchor_count_ = 0;
  Eigen::Vector3d center_ = Eigen::Vector3d::Zero();
  double radius_ = kDefaultRadius;
  double theta_ref_ = 0.0;       // 统一车辆相位（最近可靠样本处）
  double t_ref_s_ = 0.0;
  TimePoint last_rel_tp_{};      // 最近可靠样本的原始时刻
  double omega_ = 0.0;
  double alpha_ = 0.0;
  double omega_sigma_ = 1e9;
  double theta_sigma_ = 1e9;
  double alpha_sigma_ = 1e9;
  double center_sigma_ = 1e9;
  double radius_sigma_ = 1e9;
  double residual_rms_ = 0.0;
  double hold_s_ = 0.0;
  int plate_count_ = 4;
  int generation_ = 0;  // 换靶/重置代际（上层据此清空随板身份参数）
  // 每块物理板的高度偏移（相对圆中心 z）与估计标志（随板身份维护）。
  double z_off_[8] = {};
  bool has_z_[8] = {};

  // fit_line 输出暂存。
  double fit_b0 = 0.0, fit_b1 = 0.0, fit_b2 = 0.0;
  double fit_sigma_res = 0.0, fit_cov0 = 0.0, fit_cov1 = 0.0, fit_cov2 = 0.0;
};

}  // namespace rotation
}  // namespace training
