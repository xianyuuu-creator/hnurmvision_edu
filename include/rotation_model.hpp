#pragma once
// 第十轮重构：旋转装甲板的统一车辆相位模型（稀疏观测下的完整运动学）。
//
// 模型：板 i 的世界位置 P_i(t) = C + R·u(θ(t) + i·2π/N)，u(φ)=(cos φ, sin φ, 0)
//       统一车辆相位 θ(t) = θ0 + ω·(t−t0) + ½α·(t−t0)²（α 由岭回归约束，
//       数据不足时自动趋 0）。
//       θ 与位置角 φ_obs 的关系：θ_obs = φ_obs − k·2π/N，k 取使
//       |wrap(θ_obs − θ_pred)| 最小的槽位——换板只更新槽位，不切断相位链。
//
// 与旧版（第五~九轮）的关键区别：
//   1) 相位锚点持久化：θ 的参考锚点只在真正断链/初始化时重设，不随滑动窗口
//      首样本变化。旧版每次 refit 把窗口第一条样本的位置角当锚点，窗口滑动
//      跨过换板时 θ_now 跳变 ±π/2，命中点在板与板之间横跳（抽动根因之一）。
//   2) 预测式槽位关联：每条观测按"上一个可靠样本 θ + ω·Δt"（链式）预测
//      当前相位，时间缺口 > kChainGap 才改用持久锚点预测或重新锚定；
//      关联残差超门限的观测直接判为不可靠（假检测/歧义），只降权不污染 ω。
//   3) 全部观测入窗（不再只吃同板关联观测）；权重 = 槽位关联置信度 ×
//      PnP 位置不确定度（∝距离）× 法线一致性（软约束）× 鲁棒残差重加权。
//      法线仍不作 ω 回归输入（第五轮结论：斜视角下法线角速率有系统偏差）。
//   4) 圆心/半径连续时间估计：新拟合相对上一估计限步长平滑，杜绝窗口更新
//      造成的跳变；圆心/半径/相位估计共用同一套样本，彼此一致。
//   5) 前向预测验证：留一法检验最近样本（不含该样本的拟合必须能预测它），
//      不只回看整体拟合残差。
//   6) 有界外推：相位不确定性 σ_θ(t)=σ_θ0+σ_ω·t 增长到槽位关联歧义门限
//      kPhaseTol 之前的时长为最大外推时间（上限 kHoldMax），超过即停止
//      使用该模型——预测有效期由不确定度与运动速度决定，不无限外推。
//   7) 板数 N 从车辆模型配置读入（set_plate_count），不再硬编码。
//
// 仍然保持：Kåsa 代数种子 + 高斯牛顿几何精化（第八轮）；kMinSamples=8
// （第八轮按真实旋转靶稀疏观测调定）；kWindowArc 第八轮 2.0→1.0、第十轮
// 1.0→0.7（有 r 先验钉住退化方向 + 法线种子，短弧仍可确定圆心）。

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
constexpr std::size_t kSeedSamples = 20;  // 法线种子只用最近 20 条（换靶切换快）
// 关联的圆一致性门：观测到当前圆心的距离与半径差超过它判为异簇/假检测。
constexpr double kCircleGate = 0.10;  // m（≈12σ_pos，远小于异靶距离）
constexpr std::size_t kMinSamples = 8;  // 回归所需可靠样本下限（第八轮 12→8）
// 圆心/半径可观测所需弧长（第十轮：第八轮 2.0→1.0；有 r 先验钉住退化
// 方向后，短弧上圆心由法线种子 + 几何残差仍可确定，实测稀疏观测下
// 采样弧长达到 1.0 需 5~6 s（弧段极值采样概率低），0.7 rad 在 ~2 s 内
// 可达，σ_Cx ≈ σ_pos/(sin(0.35)·√n) ≈ 8 mm，满足瞄准精度）。
constexpr double kWindowArc = 0.7;
constexpr double kMinArc = 0.5;         // rad，ω 回归所需统一相位跨度
constexpr double kChainGap = 0.5;       // s，断链判定的最小时间缺口
constexpr double kChainGapHardMax = 3.0; // s，断链判定的时间缺口上限
// 断链判定（第十轮）：不是固定 0.5 s，而是"预测不确定度达到槽位关联
// 歧义门限"的时间——(σ_ω+漂移先验)·gap ≤ kPhaseTol−kAssocSigma 时槽位
// 仍可唯一关联，相位链不因观测空窗中断（0.5 s 固定门在稀疏观测下会
// 把回归段反复切断，可靠样本永远凑不满）。σ_ω 未收敛时用漂移先验
// （~2 s），收敛后更长（~5 s），上下限 [kChainGap, kChainGapHardMax]。
constexpr double kAssocGate = 0.35;     // rad，槽位关联残差超过即判不可靠
constexpr double kAssocSigma = 0.12;    // rad，关联置信度权重尺度
constexpr double kNormalSigma = 0.25;   // rad，法线一致性软约束尺度
constexpr double kNormalReject = 0.8;   // rad，法线与位置角差超过即拒（假检测）
constexpr double kChainWeightMin = 0.3; // 权重达到它才可作链式预测锚点
constexpr double kMaxExpectedOmega = 3.0;  // rad/s，|ω| 物理上限
// 第十三轮：0.3 → 0.15。σ_ω=0.25 的拟合（误差 12%）也能通过旧门并接管，
// 命中提前量随之失真；真实数据 σ_ω≈0.06、离线收敛后 0.003~0.007，
// 0.15 留 2 倍以上裕量，同时挡住弱拟合进入 ACTIVE。
constexpr double kMaxOmegaSigma = 0.15;  // rad/s，σ_ω 超过即不可信
constexpr double kMaxAlpha = 1.0;       // rad/s²，|α| 物理上限
constexpr double kAlphaPrior = 0.3;     // rad/s²，α 岭回归先验
constexpr double kRobustSigma = 2.5;    // 鲁棒重加权：|r| > kRobustSigma·σ 按比例降权
constexpr double kMaxResidual = 0.025;  // m，圆拟合几何残差 RMS 门
constexpr double kRadiusMin = 0.08;     // m
constexpr double kRadiusMax = 0.50;     // m
constexpr double kCenterRangeMin = 0.3; // m
constexpr double kCenterRangeMax = 15.0;// m
constexpr double kMaxCenterStep = 0.03; // m，圆心每次拟合的最大平滑步长（稳态）
constexpr double kMaxRadiusStep = 0.02; // m，半径每次拟合的最大平滑步长
// 门控拟合与当前估计差超过它 = 目标切换/初始收敛：直接采用（平滑步长
// 只防窗口更新的小幅跳变，不拖慢初始收敛）。
// 第十三轮：0.30 → 1.0。0.30 时同一目标上一次"通过门控但偏离 0.35 m"的
// 坏拟合会被直接采纳，圆心瞬移 → 预测偏移（甩飞诱因）；训练场景换靶
// 位移以米计，1.0 m 仍能即时采纳换靶，0.3~1.0 m 的偏差走限步长平滑。
constexpr double kCenterReinitJump = 1.0;  // m
// 第十三轮：模型长期失效后的相位重锚定时长——超过它丢弃旧相位基准与
// 全部槽位赋值，观测重新关联（换靶后旧 θ_ref/ω 按旧转速预测，新目标
// 样本残差必超关联门，不重锚定旋转分支将永久失效）。
constexpr double kStaleReanchorS = 1.5;    // s
constexpr double kHardRejectSigma = 4.0;   // 硬拒：|r| > 4σ 的样本置 0 再拟合
// 连续时间估计先验权重：GN 代价中向"上一帧已接受估计"加 Tikhonov 项
// λ·(‖C−C_prev‖²+(r−r_prev)²)。部分弧上 (Cx,r) 弱可观测，无先验时 GN
// 会滑向"大圆套短弧"的退化解（实测 r=1.23、rms 却只 0.014，数据本身
// 分辨不了）；先验把漂移钉在上一估计附近，数据充分时仍能逐步跟随真实
// 变化（收敛率 ≈ 数据权重/(数据权重+λ)，约 40/43 每轮）。
// 第十三轮：3 → 8。(Cx,r) 弱方向近似平坦，稳健重加权的残差不对称会让
// 拟合沿谷底缓慢漂移（实测 r 0.21→0.25、c 随之下移 ~5 cm）；先验权重 8
// 时漂移被阻尼到 ~1/6，仍允许数据逐步修正真实半径。
constexpr double kCenterPriorWeight = 8.0;
// 第十三轮：首次拟合的半径先验权重。部分弧的几何代价在 (Cx,r) 弱方向
// 近似平坦，±0.61 rad 弧上 (2.37,0.26) 与真值 (2.8,0.21) 的拟合残差几乎
// 相同；先验只有 3 时第一次拟合可能落入浅分支并被"直接采纳"，之后
// Cx/r 先验追着错误分支跑（实测 r 0.226→0.26 漂移、c 锁死在 2.37）。
// 首次拟合把 r 钉在已知设备参数 0.21（权重 12：错误分支 r=0.26 的惩罚
// 0.03 ≫ 数据残差 ~0.002），错误分支在构造上被排除；后续拟合恢复
// 弱先验，数据可逐步修正真实半径。
constexpr double kFirstRadiusPriorWeight = 12.0;
constexpr double kPhaseTol = 0.35;      // rad，槽位关联歧义门限（≈0.9·π/N，N=4）
constexpr double kOmegaDriftPrior = 0.1;// rad/s，未建模角速度漂移先验
// 第十三轮：未收敛期引导 ω 的偏差尺度。引导 ω 来自法线角速率，实测比
// 真值低 ~22%（第五轮）；偏差随 gap 累积（0.6 s ≈0.26 rad），残差刚过门
// 时可靠样本饿死、回归段永远凑不满 8 条（实测 seed 21 场景）。把引导
// 偏差纳入关联置信度尺度：槽位选择仍正确（偏差 < 槽位歧义门），只是
// 权重随 gap 合理衰减；模型收敛后（has_theta_）该项为 0。
constexpr double kGuideBiasOmega = 0.3;  // rad/s
constexpr double kHoldMax = 1.0;        // s，模型外推硬上限（与整车保持超时同源）
constexpr double kForwardSigma = 3.0;   // 前向预测验证的 σ 倍数

class Model {
 public:
  Model() = default;

  // N 从当前车辆模型配置读入（lesson04 的 kPlateCount），不重复硬编码。
  void set_plate_count(int n) { plate_count_ = n > 0 ? n : 4; }
  int plate_count() const { return plate_count_; }

  // 本帧的每一条观测都调用一次（任意板；槽位关联在模型内部完成）。
  // yaw 是板外法线水平朝向角，仅作观测真伪软约束，不参与 ω 回归。
  void add(double x, double y, double z, double yaw, TimePoint t) {
    if (!has_t0_) {
      t0_ = t;
      has_t0_ = true;
    }
    window_.push_back(
        Sample{x, y, z, yaw, dt_seconds(t, t0_), 0.0, 0.0, 0.0, 0.0, false, false});
    while (window_.size() > kMaxWindow) window_.pop_front();
    refit();
  }

  // 最近一次 refit 的全部门限是否通过。
  bool valid() const { return valid_; }
  // 最近一次 refit 的失败原因（0=通过；诊断用，不参与控制）。
  int fail_reason() const { return fail_reason_; }
  // 最近一次 add 的观测是否被接受为可靠样本（槽位关联 + 权重门）。
  // 第十轮：可信度状态机的证据计数改用它（统一模型的接受证据），
  // 不再依赖同板 EKF 的接受计数——EKF 发散时 RM 证据仍然积累。
  bool accepted_last_add() const { return accepted_last_add_; }


  // 此刻是否仍可用该模型做有界预测（valid + 不确定度决定的外推有效期）。
  bool predict_ok(TimePoint now) const {
    if (!valid_ || !has_theta_) return false;
    const double dt = dt_seconds(now, last_rel_tp_);
    return dt >= -1e-3 && dt <= hold_s_;
  }
  double hold_seconds() const { return hold_s_; }

  Eigen::Vector3d center() const { return center_; }
  double radius() const { return radius_; }
  double omega() const { return omega_; }
  double alpha() const { return alpha_; }
  double omega_sigma() const { return omega_sigma_; }
  double theta_sigma() const { return theta_sigma_; }
  double center_sigma() const { return center_sigma_; }
  double radius_sigma() const { return radius_sigma_; }
  double residual_rms() const { return residual_rms_; }

  // 统一车辆相位（持久锚点外推，跨 refit 连续，不再随窗口首样本跳变）。
  double theta_now() const { return theta_ref_; }

  // 统一车辆相位与圆心对应的参考时刻（最近可靠样本时刻）。
  // 第十一轮：供上层把"圆心的时刻"与"相位/观测的时刻"统一到同一时间
  // 基准（圆心 = 窗口平均，外推到图像时刻用同一 dt）。
  TimePoint ref_time() const { return last_rel_tp_; }

  // 任意时刻的统一车辆相位：θ(t) = θ_ref + ω·Δt + ½α·Δt²。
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
    radius_ = 0.21;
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
    last_valid_tp_ = TimePoint{};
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

  void refit() {
    valid_ = false;
    fail_reason_ = 0;
    accepted_last_add_ = false;
    const std::size_t n = window_.size();

    // 第十三轮：有观测流入但拟合持续不过门超过 kStaleReanchorS——
    // 旧相位基准（θ_ref/ω）与旧目标绑定，继续用它预测新目标样本必然
    // 关联失败；丢弃基准与全部槽位赋值，窗口保留供圆拟合重新收敛，
    // 下一轮 refit 从 k=0 重新锚定相位链。
    if (has_theta_ && !window_.empty() &&
        last_valid_tp_.time_since_epoch().count() != 0) {
      const double since_valid_s =
          window_.back().t_s - dt_seconds(last_valid_tp_, t0_);
      if (since_valid_s > kStaleReanchorS) {
        has_theta_ = false;
        theta_ref_ = 0.0;
        t_ref_s_ = 0.0;
        omega_ = 0.0;
        alpha_ = 0.0;
        omega_sigma_ = 1e9;
        theta_sigma_ = 1e9;
        alpha_sigma_ = 1e9;
        hold_s_ = 0.0;
        for (Sample& smp : window_) {
          smp.assigned = false;
          smp.theta = 0.0;
          smp.weight = 0.0;
          smp.seg_break = false;
        }
      }
    }

    // ---- 1) 圆拟合（位置几何，与槽位无关）----
    //     加权 Kåsa 代数种子 + 阻尼高斯牛顿精化，外层 IRLS 鲁棒重加权：
    //     假检测（能量机关灯条等，位置偏差 0.5~0.9 m）按残差/MAD 尺度降权，
    //     不允许污染圆心/半径估计与几何残差门（第十轮）。
    bool circle_ok = false;
    double rms = 1e9;
    if (n >= 3) {
      std::vector<double> wc(n, 1.0);
      double cx = 0.0, cy = 0.0, cr = 0.0;
      double a11 = 0.0, a22 = 0.0, a33 = 0.0;
      bool geometric_fit_ok = false;
      for (int irls = 0; irls < 2; ++irls) {
        // ---- 播种（第十三轮重构：热启动，Kåsa 不再参与）----
        // 旧版 IRLS 每轮都用 Kåsa 重新播种：Kåsa 在短弧上偏向"镜像分支"
        // （圆心落在相机与板之间，r 相同时残差同样小），第 1~3 轮把第 0 轮
        // 法线种子的正确结果覆盖，镜像分支被采纳后 Cx/r 先验又把它锁死
        // （实测 c 锁死在 2.37、r 漂到 0.26，真值 (2.8,0.21)）。
        // 现改为：首轮 = 法线种子（无上一估计时）或上一已接受估计；
        // 后续轮 = 上一轮 GN 结果热启动。Kåsa 的代数种子完全移除。
        if (irls == 0) {
          // 法线种子（第十轮建立，第十三轮修符号 + 每次 refit 都用）：
          // 板位置 p = C + r·u(yaw)（u(yaw)=板外法线=板方向），故
          // C = p − r·u(yaw)。旧版写成 p + r·u(yaw)（种子偏差 ≈2r）；且
          // 只在首次拟合使用、之后用上一圆心热启动——换靶时旧圆心恰在
          // 新目标"镜像分支"一侧，GN 从旧圆心一步落入镜像（实测换靶后
          // 圆心卡死在旧值）。法线种子直接由当前观测估计真值圆心，天然
          // 落在正确分支，且 O(n) 廉价，故每轮 refit 都用作首轮种子。
          // 中位数稳健。
          // 只用最近 kSeedSamples 条样本（多数簇更快切换：换靶后新目标
          // ≈2.2 s 即占多数，而不是整个 60 条窗口的 ≈6.7 s）。
          const std::size_t seed_n = std::min<std::size_t>(n, kSeedSamples);
          std::vector<double> cxs, cys;
          cxs.reserve(seed_n); cys.reserve(seed_n);
          for (std::size_t k = n - seed_n; k < n; ++k) {
            cxs.push_back(window_[k].x - 0.21 * std::cos(window_[k].yaw));
            cys.push_back(window_[k].y - 0.21 * std::sin(window_[k].yaw));
          }
          std::sort(cxs.begin(), cxs.end());
          std::sort(cys.begin(), cys.end());
          cx = cxs[cxs.size() / 2];
          cy = cys[cys.size() / 2];
          cr = has_center_ ? radius_ : 0.21;
          // 权重自举（第十三轮）：按"与种子圆的几何距离"初始化 IRLS 权重。
          // 全 1 起步时，混簇数据（换靶：旧目标样本仍在窗口）的第一次拟合
          // 是两簇的折中垃圾，MAD 尺度被撑到 ~1.5 m，Huber 重加权永不触发，
          // 每轮拟合都失败（实测换靶后圆心卡死）。种子是多数簇的中位数，
          // 距种子圆 >0.2 m 的样本（异簇/坏样本）直接 0 权重起步，
          // ≤0.05 m（≈6σ_pos）保持 1，中间线性过渡。
          for (std::size_t k = 0; k < n; ++k) {
            const double dist =
                std::hypot(window_[k].x - cx, window_[k].y - cy);
            const double d = std::abs(dist - cr);
            // 硬门：距种子圆 >0.06 m（≈7σ_pos）判异簇/假检测直接置 0；
            // 物理守卫：距圆心 < r/2 的点不可能是圆周上的板（假检测落在
            // 圆心附近时旧线性过渡会保留 ~0.2 权重，实测把 r 从 0.21 拉
            // 到 0.157）。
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
          // 连续时间估计先验（第十轮）：向上一帧已接受估计加 Tikhonov 项。
          // 部分弧上 (Cx,r) 弱可观测，纯数据拟合会滑向大圆退化解；
          // 先验既防漂移又不把半径钉死（真实变化按 ~40/43 每轮收敛）。
          // 半径先验恒开：首次拟合锚在已知设备参数 0.21 m（D004 实测），
          // 且用强权重钉住（防部分弧浅分支）；已收敛后恢复弱先验，
          // 数据可逐步修正真实半径（第十三轮）。
          const double r_prior_w =
              has_center_ ? kCenterPriorWeight : kFirstRadiusPriorWeight;
          const double r_prior_target = has_center_ ? radius_ : 0.21;
          jt_e[2] += r_prior_w * (cr - r_prior_target);
          jt_j[2][2] += r_prior_w;
          // 第十三轮：移除 Cx/Cy 先验。先验把拟合钉在旧圆心附近，换靶时
          // （新圆心跳变 > kCenterReinitJump）拟合被先验拖在中间态、残差
          // 超门、永远不被采纳，圆心卡死（实测换靶后 c 停在旧圆心）。
          // 连续性改由"采纳 vs 限步长平滑"承担；大圆退化由 r 先验挡住、
          // 镜像分支由物理守卫挡住，Cx 先验已无必要。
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
        // 第十三轮：圆拟合的 MAD/Huber 重加权移除——种子一致性自举权重
        // （距种子圆 >0.2 m 置 0）已经完成异簇/坏样本剔除；MAD 重加权对
        // 残差大的外侧弧样本持续降权，等效于弧段变窄，拟合沿 (Cx,r) 谷底
        // 缓慢漂向浅分支（实测 r 0.21→0.26、c 下移 ~5 cm）。权重固定后
        // 几何 LS 无偏，r 停在真值附近。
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
          sum2 += wc[k] * (dr * dr + (window_[k].z - cz) * (window_[k].z - cz));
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
        // 第十三轮：镜像分支物理守卫——相机（原点）在车辆圆外，圆心到
        // 相机的水平距离必然大于最近观测板到相机的水平距离；镜像分支的
        // 圆心落在相机与板之间，不满足此约束，在构造上排除。
        double min_plate_range = 1e18;
        for (std::size_t k = 0; k < n; ++k) {
          if (wc[k] < 0.5) continue;
          min_plate_range =
              std::min(min_plate_range, std::hypot(window_[k].x, window_[k].y));
        }
        const double center_range_h = std::hypot(cx, cy);
        if (cr < kRadiusMin || cr > kRadiusMax) fail_reason_ = 26;
        else if (center_range < kCenterRangeMin || center_range > kCenterRangeMax)
          fail_reason_ = 27;
        else if (rms > kMaxResidual) fail_reason_ = 28;
        else if (!(center_range_h >= min_plate_range)) fail_reason_ = 30;
        if (cr >= kRadiusMin && cr <= kRadiusMax &&
            center_range >= kCenterRangeMin &&
            center_range <= kCenterRangeMax && rms <= kMaxResidual &&
            center_range_h >= min_plate_range) {
          // 窗口弧长门（只算鲁棒权重内的样本）：不足 kWindowArc 时 C/r
          // 不可信（部分弧拟合偏差）。
          double a_min = spread.front(), a_max = spread.front();
          for (double v : spread) {
            a_min = std::min(a_min, v);
            a_max = std::max(a_max, v);
          }
          if (a_max - a_min < kWindowArc) fail_reason_ = 29;
          if (a_max - a_min >= kWindowArc) {
            // 连续时间估计：初始收敛/目标切换（拟合与当前估计差超
            // kCenterReinitJump）直接采用；否则限步长平滑——窗口更新
            // 不产生跳变，也不拖慢初始收敛（第十轮）。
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
    //     已赋值样本保持赋值（相位链稳定）；新样本按链式/持久锚点预测选择
    //     槽位 k：θ_obs = φ_obs − k·2π/N，k 使 |wrap(θ_obs−θ_pred)| 最小。
    //     模型未收敛时链式预测用"法线角变化率中位数"引导——法线角速率有
    //     系统偏差（第五轮），不能进 ω 回归，但偏差 22% 在 0.2 s 关联间隔上
    //     只有 ~0.09 rad，足够正确选槽位；否则 ω=0 的链式预测在稀疏观测
    //     间隔上误差超关联门，可靠样本饿死，回归永远无法起步（第十轮）。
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
        // 已赋值：权重随当前圆心/法线重算，槽位残差保持赋值时的值。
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
          // 圆一致性门（第十三轮）：异簇样本（换靶后旧模型圆心下的新目标
          // 观测）即使槽位链式自洽也不得进入回归——否则相位链追着自己的
          // 预测走（φ 恒定也能被 k* 吸收成连续链），模型对错误圆心"自洽
          // 收敛"。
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
          const double assoc_sigma = std::sqrt(
              kAssocSigma * kAssocSigma +
              std::pow(omega_sigma_eff * gap_s, 2) +
              std::pow((has_theta_ ? 0.0 : kGuideBiasOmega) * gap_s, 2));
          double w = base_weight(smp, smp.assoc_resid, range, phi, assoc_sigma);
          // 圆一致性门（第十三轮，同上）：异簇观测不进回归。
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
    // 最新样本（本帧刚 add 的观测）是否被接受为可靠样本。
    accepted_last_add_ = !window_.empty() &&
                         window_.back().weight >= kChainWeightMin;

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
    //     α 带岭先验（数据不足时自动趋 0）；一次鲁棒重加权抑制假检测。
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

    // 基线一致性（第十轮）：早期圆心不准/断链重锚可能给部分已赋值样本
    // 留下 ±槽位 的相位基准偏移；以持久锚点（已验证的 θ_ref/ω）为准，
    // 把偏移整槽位吸收掉，避免污染 θ_ref 造成相位跳变。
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
    // 第十三轮：硬拒——重加权后的拟合仍有 |r| > 4σ 的样本（中段高杠杆
    // 坏样本一次 Huber 降不干净，ω 会瞬时偏移），直接置 0 再拟合，
    // 防止错误关联污染整段角速度估计。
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
    //     不含该样本的拟合必须能在 3σ 内预测它——只看整体残差不够。
    if (idx.size() >= kMinSamples + 1) {
      const bool loo_ok = fit_line(true);
      const double loo_pred =
          fit_b0 + fit_b1 * (window_[idx.back()].t_s - t_anchor) +
          0.5 * fit_b2 * std::pow(window_[idx.back()].t_s - t_anchor, 2);
      // 容差 = 模型预测 σ × 留出样本自身的关联噪声 σ：留出样本的预测误差
      // 含其自身测量/关联噪声，只用 σ_res 会把正常噪声判成模型断裂。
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
      // LOO 覆盖了全量拟合参数：重新拟合，保证输出用全量数据。
      if (!fit_line(false)) return;
    }

    // ---- 6) 接受：更新持久状态 ----
    //     锚点 = 最近可靠样本（θ 连续，跨 refit 稳定；不再是窗口首样本）。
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
    // 有界外推：相位不确定度按 σ_θ(t)=σ_θ0+σ_ω·t（+½σ_α·t²）增长，
    // 接近槽位关联歧义门限前的时间即有效期；上限 kHoldMax。
    {
      const double tol = std::max(kPhaseTol - kAssocSigma - sigma_theta, 0.05);
      double h = tol / (sigma_omega + kOmegaDriftPrior);
      h = tol / (sigma_omega + kOmegaDriftPrior + 0.5 * sigma_alpha * h);
      hold_s_ = std::clamp(h, 0.0, kHoldMax);
    }
    // 有效性锁存（第十轮）：valid_ 表示"存在已验证拟合且仍在有效期"，
    // 单次 refit 失败不清除——预测是否可用由 predict_ok 的时界
    // （hold_s_，不确定度决定）统一判定，避免稀疏观测下单帧拟合失败
    // 造成 valid 反复翻转（旧版 λ/接管/开火都因此断续）。
    if (circle_ok) {
      valid_ = true;
      last_valid_tp_ = last_rel_tp_;  // 第十三轮：失效重锚定计时
    }
  }

  std::deque<Sample> window_;
  bool has_t0_ = false;
  TimePoint t0_{};

  // 持久模型状态（跨 refit 连续）。
  bool valid_ = false;
  int fail_reason_ = 0;
  TimePoint last_valid_tp_{};  // 最近一次成功拟合时刻（失效重锚定计时）
  bool has_center_ = false;
  bool has_theta_ = false;
  bool accepted_last_add_ = false;
  Eigen::Vector3d center_ = Eigen::Vector3d::Zero();
  double radius_ = 0.21;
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

  // fit_line 输出暂存。
  double fit_b0 = 0.0, fit_b1 = 0.0, fit_b2 = 0.0;
  double fit_sigma_res = 0.0, fit_cov0 = 0.0, fit_cov1 = 0.0, fit_cov2 = 0.0;
};

}  // namespace rotation
}  // namespace training
