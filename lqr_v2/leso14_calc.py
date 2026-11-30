"""LESO 14 维离线设计：读 out/ 连续模型 → c2d → 扩张扰动 → place → 仿真验证 → 生成 C 表。
用法: py -3.11 leso14_calc.py
产出: out/leso14_tables.c (固件查表) + out/leso14_sim_report.txt (仿真验证)
极点: 状态 = 0.4×eig(Ad) 保留相角(下限模 0.2), 扰动 = 0.985×4 (慢变假设, ≈15 rad/s)
"""
import re
import numpy as np
from scipy.linalg import expm
from scipy.signal import place_poles

TS = 1e-3
LS = [0.15, 0.20, 0.25, 0.30, 0.35, 0.40]
FAST = 0.4
POLE_D = 0.985
N, M = 10, 4

def c2d(A, B, Ts):
    n, m = B.shape
    Mx = np.zeros((n + m, n + m)); Mx[:n, :n] = A; Mx[:n, n:] = B
    E = expm(Mx * Ts)
    return E[:n, :n], E[:n, n:]

def load_model(L):
    tag = f"l{int(round(L*100)):03d}"
    A = np.loadtxt(f"out/A_code_{tag}.txt"); B = np.loadtxt(f"out/B_code_{tag}.txt")
    # K 从生成的 C 文件解析（避免重跑 sympy）
    txt = open(f"out/K_full_{tag}.c", encoding="utf-8").read()
    nums = re.findall(r"[-+]?\d+\.\d+", txt.split("}}")[0].split("{", 1)[1])
    K = np.array([float(x) for x in nums]).reshape(4, 10)
    return A, B, K

def design_leso(Ad, Bd):
    Ae = np.zeros((N + M, N + M)); Ae[:N, :N] = Ad; Ae[:N, N:] = Bd; Ae[N:, N:] = np.eye(M)
    Be = np.vstack([Bd, np.zeros((M, M))])
    Ce = np.hstack([np.eye(N), np.zeros((N, M))])
    ev = np.linalg.eigvals(Ae)
    poles = []
    for lam in ev[:N]:                       # 状态极点: 0.4×|λ| 保留相角
        p = FAST * lam
        if abs(p) < 0.2:                     # 下限防增益过大
            p = p / max(abs(p), 1e-12) * 0.2
        poles.append(p)
    poles += [POLE_D] * M                    # 扰动极点(慢账)
    poles = np.array(poles, dtype=complex)
    # place 需互异极点; 数值近似重根加微抖
    seen = {}
    for i, p in enumerate(poles):
        while any(abs(p - q) < 1e-5 for q in poles[:i]):
            p *= (1 + 1e-5)
        poles[i] = p
    res = place_poles(Ae.T, Ce.T, poles)
    L = res.gain_matrix.T                           # (N+M) × N
    err = np.abs(np.sort_complex(np.linalg.eigvals(Ae - L @ Ce))
                 - np.sort_complex(poles)).max()
    return Ae, Be, Ce, L, err

def deadzone_torque(u, ds, Fs, Fd, stuck_eps=1e-4):
    """静摩擦: |ds|≈0 且 |u|<Fs → 完全锁死; 否则动摩擦。返回有效力矩。"""
    if abs(ds) < stuck_eps:
        if abs(u) < Fs:
            return 0.0, True
        return u - np.sign(u) * Fd, False
    return u - np.sign(ds) * Fd, False

def simulate(Ad, Bd, K, L, Ae, Be, Ce, d_leak, Fs_tw, Fs_tp, Fd=0.35, T=3.0):
    """闭环仿真: x⁺=Ad x + Bd(u_eff), u = -Kx - L_d·d̂ (enable 开关对比)。
    扰动=物理死区非线性 + 常值泄漏 d_leak[N·m×4]。"""
    steps = int(T / TS)
    x = np.zeros(N); xe = np.zeros(N + M)
    les_on = L is not None
    stuck_cnt = [0, 0, 0, 0]
    log = []
    for k in range(steps):
        u0 = -K @ x
        dhat = xe[N:]
        u = u0 - dhat if les_on else u0
        # 死区非线性逐通道
        ue = np.zeros(M)
        for ch in range(M):
            if ch < 2:      # Tw 通道: 轮端死区
                ds = x[1]
                ue[ch], stuck = deadzone_torque(u[ch] + d_leak[ch], ds, Fs_tw, Fd)
            else:           # Tp 通道: 髋死区
                dth = x[2 * ch - 2]  # lθ=4,rθ=6? 通道2→lθ(x[4]) 通道3→rθ(x[6])
                idx = 4 if ch == 2 else 6
                dth = x[idx]
                ue[ch], stuck = deadzone_torque(u[ch] + d_leak[ch], dth, Fs_tp, Fd)
            stuck_cnt[ch] += stuck
        xn = Ad @ x + Bd @ ue
        # 观测器(无 L 时纯 LQR 对照, 不更新)
        if les_on:
            e = x - xe[:N]
            xe = Ae @ xe + Be @ u + L @ e
        x = xn
        log.append((x.copy(), xe[N:].copy()))
    return np.array([l[0] for l in log]), np.array([l[1] for l in log]), stuck_cnt

def fmt(arr, w=12, p=6):
    rows = []
    for r in arr:
        rows.append("    { " + ", ".join(f"{v:+.{p}f}f" for v in r) + " }")
    return ",\n".join(rows)

report = []
cblocks = []
for L in LS:
    A, B, K = load_model(L)
    Ad, Bd = c2d(A, B, TS)
    Ae, Be, Ce, Lg, err = design_leso(Ad, Bd)
    tag = f"l{int(round(L*100)):03d}"
    assert err < 1e-6, f"{tag} place 极点误差 {err}"
    ev_obs = np.linalg.eigvals(Ae - Lg @ Ce)
    report.append(f"[{tag}] 极点配置误差 {err:.1e} |eig(Ae-L*Ce)| 最大 {np.abs(ev_obs).max():.4f} "
                  f"(扰动极点模 {POLE_D}, 状态极点模 ≤{max(abs(p) for p in (FAST*np.linalg.eigvals(Ad))):.4f})")

    # 仿真: 场景=左 Tw 泄漏 0.8 + 左 Tp 髋死区 2.5 (11-22 实测账), 轮死区 1.2 N·m / 髋死区 2.2 N·m
    kw = dict(d_leak=np.array([0.8, 0.0, 2.5, 0.0]), Fs_tw=1.2, Fs_tp=2.2)
    xs0, xd0, sk0 = simulate(Ad, Bd, K, None, Ae, Be, Ce, **kw)
    xs1, xd1, sk1 = simulate(Ad, Bd, K, Lg, Ae, Be, Ce, **kw)
    for name, xs, xd in (("纯LQR ", xs0, xd0), ("LQR+LESO", xs1, xd1)):
        report.append(f"    {name}: 末拍 s={xs[-1,0]:+.4f} m, yaw={xs[-1,2]:+.4f} rad, "
                      f"lθ={xs[-1,4]:+.4f} rad, lTp 静滞帧 {sk1[2] if name!='纯LQR ' else sk0[2]}")
    report.append(f"    末拍 d̂ = [{xd1[-1,0]:+.3f} {xd1[-1,1]:+.3f} {xd1[-1,2]:+.3f} {xd1[-1,3]:+.3f}] N·m (真值=[0.8,0,2.5,0])")

    hdr = (f"/* LESO 14 维增益表, 腿长 {L:.2f} m, Ts=1ms, fast={FAST}, 扰动极点 {POLE_D}。\n"
           f" * 由 lqr_v2/leso14_calc.py 生成; 列序 s|ds|yaw|dyaw|lθ|ldθ|rθ|rdθ|φ|dφ, 输入 lTw|rTw|lTp|rTp。 */\n")
    cblocks.append(hdr
        + f"const float leso_Ae_{tag}[14][14] = {{\n{fmt(Ae)}\n}};\n\n"
        + f"const float leso_Be_{tag}[14][4] = {{\n{fmt(Be)}\n}};\n\n"
        + f"const float leso_L_{tag}[14][10] = {{\n{fmt(Lg)}\n}};\n\n")

open("out/leso14_tables.c", "w", encoding="utf-8").write(
    "/* 由 lqr_v2/leso14_calc.py 生成: 6 组 14 维扩张观测器表 (Ae/Be/L), 勿手改 */\n\n"
    + "\n".join(cblocks))
open("out/leso14_sim_report.txt", "w", encoding="utf-8").write("\n".join(report) + "\n")
print("\n".join(report))
print("\n已生成 out/leso14_tables.c")
