# -*- coding: utf-8 -*-
# =============================================================================
#  lbcup_panel_maix.py —— MaixCAM / MaixVision 视觉主程序（最终版·双路识别）
#
#  直接复制到 MaixVision 里点运行。Ctrl+C 或点停止即退出。
#
#  这一版同时做两件事，互不影响：
#    ① 数字牌（0x10）：红面板里的白色 8x8 点阵数字 1/2/3 -> 路线
#    ② 灯牌  （0x11）：圆形 LED 的红/绿/黄                  -> 灯色
#    外加心跳（0x12，1Hz，带 协议版本 + 软件版本 + 帧率）
#
#  ---------------------------------------------------------------------------
#  ① 数字识别（在设备上用 15 张真机帧验证：14/15）
#     1) 两级定位：先用"高饱和红"找面板，再在面板内用"白度(min)"找灯珠阵列
#        —— ROI 只是搜索范围，定位照跑（2026-11-29 实测：把 ROI 当板面会糊）
#     2) crop 后 resize 到 64x64，按 8x8 块求均值（**整块平均**，和字模一致）
#     3) 用 min(R,G,B) 判亮：白灯珠 250 / 红光底 40（用 max 的话面板过曝后看不了）
#     4) 64 位图样与真机采的 3 套字模比汉明（带 ±1 平移变体）
#     5) 连续 3 次同号才更新路线，分叉处由主控锁定
#
#  ② 灯色识别（在设备上用 66 张真机帧验证：66/66）
#     1) 灯的**中心过曝纯白**，颜色只在光晕上 —— 判色绝不能取最亮像素
#     2) 掩膜 = 够鲜艳 + 够亮（白芯 sat≈0 被挡住）
#     3) 以掩膜中位数为中心开窗，只对窗口内像素求平均（近似"取最大发光块"）
#     4) 实测阈值：红 R-G>=40&R-B>=30 / 绿 G-R>=40&G-B>=30 / 黄 min(R,G)-B>=40&|R-G|<=45
#
#  ③ 帧率（设备实测，1280x960）：
#       抓帧 17ms + 数字采样 8ms + 灯色判色 ~5ms ≈ 30ms/帧 -> 30fps 上限
#       定位每 3 帧一次（19ms），实际 20~25fps，协议要求 >=10Hz
#
#  协议：《萝卜杯_视觉串口协议 V1.0》（V2 心跳扩展）
#    AA 55 | VER | TYPE | LEN | DATA... | CRC8
#    TYPE 0x10 数字(route,conf,ttl,seq) 0x11 灯色(color,conf,ttl,seq) 0x12 心跳(state,fps)
#    CRC8: poly 0x07 init 0x00 不反射 不异或；"123456789" -> 0xF4
#    心跳 state: bit0 在线 / bit1 帧率有效 / bit2..4 软件版本(=2)
# =============================================================================

import time
import sys
import numpy as np

# ------------------------------- 用户配置 -----------------------------------
# ★★★ 调试开关（MaixVision 里点"运行"不会传命令行参数，所以一切都靠这几个开关）★★★
# 2026-11-28 已按当前任务预设好：开预览 + 开采集。等你把 1/2/3 三套模板贴完，
# 把 DEBUG_CAPTURE 改回 False 就进入识别模式。
DEBUG_SHOW = False        # 开预览（画面上叠加 ROI 框 / 网格 / 识别结果）
DEBUG_GRID = True         # 终端每秒打印 8x8 ASCII（和画面互相印证）
DEBUG_TIMING = True       # True = 每秒打印 定位/采样 分段耗时（调帧率用）
DEBUG_SAVE = False        # True = 存一张原始帧 + 框内放大图到 /root/ 然后退出（发我用来精确算 ROI）
DEBUG_DIAG = False        # True = 每秒打印诊断块（亮度/颜色得分/帧率）
DEBUG_SNAP_S = 0          # >0 = 每隔这么多秒把画面存成 /root/snap.jpg（预览打不开时的备用）
DEBUG_RULER = False       # True = 画坐标标尺（每 40 像素一条），截图后可以直接读坐标
# ★ 字模采集：显示 1/2/3 各跑一次，自动采 3 份一致样后退出；贴完模板改回 False
DEBUG_CAPTURE = False

# =============================================================================
#  ★ 拍照开关（调试取样用）：打开后每隔 SNAP_GAP 秒存一张到 /root/，
#    存满 SNAP_N 张自动退出。文件名带 SNAP_TAG，一次拍一个目标：
#
#      拍"数字 1"：  DEBUG_SNAP = True   SNAP_TAG = "d1"
#      拍"数字 2"：  SNAP_TAG = "d2"
#      拍"数字 3"：  SNAP_TAG = "d3"
#      拍"灯色"：    SNAP_TAG = "lt"     （灯自己会变色，多拍几张）
#
#    拍照时识别照常跑，所以日志能同时告诉你"这个取景认不认得出"。
#    拍完用 MaixVision 的「设备文件管理器」把 /root/snap_<tag>_*.jpg 拉下来。
# =============================================================================
DEBUG_SNAP = False        # True = 进入拍照模式
SNAP_TAG = "d1"           # 文件名前缀（d1/d2/d3/lt ...）
SNAP_N = 5                # 拍几张
SNAP_GAP = 0.8            # 间隔几秒

# ---- 功能开关（单独测某一路时用）----
RUN_DIGIT = True          # 号码牌识别（0x10）
RUN_LIGHT = True          # 灯色识别（0x11）

CFG = {
    # 串口：MaixCAM 常用 /dev/ttyS0（A16/A17）；不确定就先设 None 只打印
    "uart_dev": "/dev/ttyS0",
    "uart_baud": 115200,

    # 采集分辨率。2026-11-29 在**比赛距离**下实测（同一块牌子）：
    #   320x240  -> 灯珠节距 2.8 px   ✗ 完全不可用
    #   640x480  -> 灯珠节距 5.5 px   ✗ 一直用的就是这档，所以从来没认出来
    #   800x600  -> 7.0 px            ✗
    #   1280x720 -> 8.5 px            ✗ 视场反而更宽（全画幅缩放）
    #   1280x960 -> 11.4 px           ○ 可识别（实测 13/15）
    #   1600x1200-> 14.0 px           ○
    #   1920x1080-> 12.5 px           ○
    #   2560x1440-> 16.8 px           ◎ 最佳
    # 选 1280x960：节距够用，而且实测定位 11.4ms / 逐帧 1.6ms / 抓帧 30ms -> 约 33fps。
    # 注意：640x480 是传感器**中心裁剪**（视场窄），1280x720 是**全画幅缩放**（视场宽、
    # 物体反而更小），所以不能按"分辨率越高物体越大"直觉选。
    "cam_w": 1280,
    "cam_h": 960,

    # ---- 定位灯珠阵列 ----
    # 判据：**高饱和 + 够亮** = 彩色发光体（灯牌）。
    # 现场截图实测：这个判断能排掉两样东西——
    #   白窗户 (亮但 sat≈10)  ✗
    #   白墙/白灯 (亮但低饱和) ✗
    #   红色数字 (243,30,20) sat≈223 ✓
    # 之前用"亮+低饱和"找白灯珠，结果找到的是白窗户，框住了半个房间。
    "loc_vmin": 100.0,       # 亮度下限
    "loc_min_px": 60,        # 彩色像素少于这个数就认为没找到
    "loc_min_side": 20,      # 发光体最小边长（红色数字本身就很小）
    # 每多少帧做一次完整识别（定位+采样+分类）。
    # 设备实测：一次完整识别约 90~110ms，中间帧只 read（17~34ms）。
    # 协议只要求 10Hz 上报，不需要每帧都识别；调大这个数能明显提高显示帧率。
    #   proc_every=1 -> 每帧都识别，约 9fps
    #   proc_every=3 -> 约 20fps（识别 ~10Hz）
    "proc_every": 1,
    "locate_every": 3,       # 识别帧里，每隔多少帧重新定位（否则沿用上次的框）

    # ---- 防误锁三件套（2026-11-29 加，换数字时框会跳到消防栓上）----
    # 方案1 搜索窗口：有旧框时只在它 1.8 倍范围内找红色面板；
    #        找不到（牌子跑出去了）才放开全画面，所以不会丢目标。
    "search_window": 1.8,
    # 方案2 连续确认：与旧框差异大的新框要连续这么多帧一致才采纳（原来是 2 帧，太松）
    "confirm_frames": 4,
    # 方案3 几何自检：真机参考帧实测阵列 w 65~76、h 82~90、长宽比 0.73~0.89，
    #        这里给宽松但能挡住消防栓之类杂物的范围
    "geo_min_side": 45,
    "geo_max_side": 170,
    # ★ 白像素占阵列框的比例（2026-12-02 用 15 张真机帧实测：0.073~0.201）
    #   低于下限 -> 几乎没白，是红色挡板/红墙，不是牌子
    #   高于上限 -> 整块发白，是过曝糊块（采出来是实心块，认不出）
    # ★ 数码牌形状校验（2026-12-12 用 25 张真牌子 + 66 张无牌帧标定）
    #   长宽比：真牌子 0.73~1.05；误报的长条是 1.9~3.6
    "panel_ar_min": 0.55,
    "panel_ar_max": 1.60,
    #   实心度：真牌子是离散点阵 0~0.38；灯牌是实心圆盘 0.76~0.80
    "panel_solid_max": 0.55,
    "dot_white_min": 0.03,
    "dot_white_max": 0.75,
    "geo_ar_lo": 0.40,
    "geo_ar_hi": 2.20,

    # ---- 采集模式（DEBUG_CAPTURE）----
    # capture_auto=True：用自动定位的框采（比赛运行时也是它，采/用同源）；
    #                    但要求框**连续稳定**才采，动一下就清零重等。
    # capture_auto=False：用 cfg["roi"] 固定框采（设备摆稳时最可靠）。
    "capture_auto": True,
    "capture_stable": 15,    # 框连续多少帧不变才算稳定（约 0.4 秒）
    "capture_margin": 1.05,  # 采样前微扩 5%（外扩太多会把数字挤到中间、丢分辨率）
    # capture_auto=False / 存图模式时才用这个固定框（1280x960 坐标系）
    "roi": (192, 104, 256, 256),

    # ---- 判亮 ----
    "on_level": 0.45,
    "min_contrast": 15.0,     # 亮暗差下限，太小说明没图案
    # 判亮用哪个通道：你的牌子是红色发光数字 (243,30,20)
    #   max = 243（红） ✓   min = 20（≈黑） ✗
    # 判亮用哪个通道：灯珠是**白点**、面板底是**红光**（设备原始帧实测）
    #   白灯珠 (250,250,250) -> min=250
    #   红色面板 (255,60,40) -> min=40      ← 差 210，极干净
    # 所以用 min（白度）。用 max 的话 R 通道全在 213~255，没有对比度。
    "lum_mode": "min",
    # 绝对亮度下限：最亮的那批格子（92 分位）必须真的够亮。
    # 没有这一条的话，纯黑/极暗画面里分位数归一化会"凭空造出图案"，
    # 32 格子乱亮、还可能在暗处凑出一个假数字（主控会锁死错路线）。
    "min_abs_lum": 70.0,

    # 判色：通道差门槛
    "color_margin": 20.0,     # 最高分与次高分的最小差距
    # 判色只用"有颜色"的格子（辉光/灯体），**不用最亮的格子**。
    # 实拍证明：8x8 灯珠是白芯（过曝），红色在灯珠之间的辉光里。
    # 拿亮格子平均 -> 取到白色 -> margin 只有 -4，判不出颜色；
    # 拿饱和格子平均 -> margin 167，稳。（实拍图实测）
    "color_sat": 60.0,        # max-min 至少这么大才算"有颜色"
    "color_vmin": 80.0,       # 太暗的像素不参与（噪声）

    # 分类门限（与 C++ 版一致）
    "max_hamming": 14,
    "min_margin": 3,
    "max_on_ratio": 0.75,     # 超过 48/64 格视为全亮/圆斑，不是数字

    # 发送节奏
    "light_hz": 20,           # 灯色帧频率
    "route_hz": 1,            # 稳定路线重发频率
    "heartbeat_hz": 1,

    # ---- 灯牌判色（0x11）----
    # ROI 是 1280x960 坐标；现场按安装角度标（用预览看框，或存图量坐标）
    "light_roi": (384, 96, 512, 432),
    "light_every": 2,         # 每几帧判一次灯色（★ 2：原来每帧判一次要多花 30~70ms，
                              #   板上实测 fps 被拖到 9~10；灯变色慢，2 帧判一次足够）
    "light_div": 6,           # 判色前把 ROI 缩小这么多倍（6 -> 85x72，够准又快）
    "light_sat_min": 50,      # 够鲜艳才算"发光像素"
    "light_val_min": 100,     # 亮度下限（实测 红光晕125/绿143/黄158；画面里的红挡板只有60~90）
    "light_min_px": 30,       # 发光像素少于此 -> 认为没灯
    "light_win": 0.30,        # 以中位数为中心的开窗比例（近似"取最大发光块"）
    # 判色阈值（实测光晕平均 RGB：红(125,23,47) 绿(33,143,83) 黄(158,145,80)）
    "red_rg": 40,             # 红: R-G 下限
    "red_rb": 30,             # 红: R-B 下限
    "grn_gr": 40,             # 绿: G-R 下限
    "grn_gb": 30,             # 绿: G-B 下限
    "yel_b": 40,              # 黄: min(R,G)-B 下限
    "yel_rg_max": 45,         # 黄: |R-G| 上限

    # 锁路线：连续几帧同号
    "latch_frames": 3,

    # 显示预览（很吃性能，调试时再开）。--show 打开，--show-every=N 每 N 帧显示一次
    "show_every": 2,

    # 曝光 / 增益：0 = 不动它（保持自动曝光）
    # ★ 帧率低的时候先看这两个：暗环境里自动曝光会把曝光时间拉长到 70~80ms，
    #   帧率自然掉到 11 帧。强制一个短曝光就能把帧率拉回来（代价是画面变暗）。
    # ★ 曝光控制（2026-12-02 设备实测）：
    #   现场牌子经常过曝成一团白，8x8 点阵结构全烧掉 -> 认不出。
    #   MaixCAM 这版固件上 **exposure() 的单位不是微秒**（设 2000~20000 全黑，废），
    #   真正好用的是 luma()：它设的是"自动曝光的目标亮度"，越小越暗。
    #   实测（同一块牌子，8x8 点阵对比度 / 过曝像素占比）：
    #     auto(luma=50) 255 / 7.4%  <- 过曝，认不出
    #     luma=40       225 / 0%
    #     luma=30       207 / 0%   <- 对比度最高，选它
    #     luma=25       194 / 0%
    #     luma=20       180 / 0%
    # 太亮就往下调（20~25），太暗就往上调（35~40）。设 0 = 不动（保持固件默认）。
    "cam_luma": 30,

    # ★ 自动压曝光（2026-12-02 加，2026-12-13 按要求恢复为"开机 8 档阶梯"）
    #   行为：开机从亮到暗逐档试，直到"牌内过曝像素 <= overexposed_max"就停；
    #         找不到牌子就保持最后一档，最后回落 luma_start。
    #   代价：实测约 1.7 秒（8 档 × 7 帧），已计入启动时间。
    #   运行中的自动降档默认**不启用**（要启用需把 ladder 关掉、auto 打开）。
    #   开机从亮到暗逐档下调 luma，直到 roi 里过曝像素（>=250）占比 <= overexposed_max。
    #   为什么必须自动：现场牌子经常烧成一团白，8x8 点阵结构一烧掉就永远认不出；
    #   而且不同角度最佳档位不一样（板上实测 luma=30 仍然偏亮）。
    #   启动时会打印 [exp] luma=.. -> 过曝像素 x%，最后一行告诉你采用了哪档。
    "cam_auto_luma": True,     # 开机逐档试曝光（运行中的自动降档因 ladder=True 而不启用）
    "overexposed_max": 0.01,                      # 允许的过曝像素比例
    # ★ 2026-12-13：开机**不再**逐档试曝光（实测 8 档×7 帧要 1.72 秒，白等）。
    #   现在开机直接用 luma_start，运行中只看"牌内亮格数"按需往下调：
    #   牌内 on>46 说明偏亮 -> 降到 luma_steps 的下一档，最多降 len(steps) 次。
    "luma_start": 30,                             # 开机档位（实测安全值）
    "luma_steps": (26, 22, 18, 15, 12),           # 运行中按需往下调的顺序
    "luma_on_high": 46,                           # 亮格数超过它认为偏亮
    "cam_luma_ladder_at_boot": True,                  # ★ 开机跑 8 档阶梯（按要求恢复）

    "cam_exp_us": 0,   # 例如 15000 = 15ms 曝光 -> 帧率上限约 60fps
    "cam_gain": 0,     # 例如 3000（不同固件单位不同，先试 1000~8000）
}

# =============================================================================
#  采样网格：N x N
#  2026-11-28 实测：现场灯牌是【实心笔画数字】，数字在框里只占 3~4 格（8x8），
#  "3" 的两段弧线物理上装不下，采出来永远是糊块。所以网格从 8x8 改成 16x16：
#  同样的框，每格从 17.5px 变成 8.75px，数字占 6~8 格，结构就出来了。
#  改 N 之后不需要动别的地方——所有位运算/模板/采样都按 N 推导。
# =============================================================================
# 网格边长 N：现场灯牌实测是 **8x8 点阵**（灯珠节距 8 px @ 面板 80px 宽），
# 所以 N 必须等于 8，让每格正好盖住一颗灯珠。
# （2026-11-28 用设备原始帧 frame_0101_003839.png 量出来的确定值）
N = 8
N2 = N * N

# ------------------------------- 字模 ---------------------------------------
# 先用 8x8 的标准点阵字库，进程启动时**自动放大 2 倍**成 16x16 作为初始模板。
# 真机模板请用 DEBUG_CAPTURE 从实物采（会打印 16 行，直接覆盖这里）。
_TEMPLATES8 = {
    # ★ 下面三套都是 2026-11-29 用**真实牌子**的参考帧多数表决生成的
    #   （03_测试向量/实物参考图/ 里 15 张，1280x960，节距 10.2~11.2px）。
    #   交叉验证 15/15 全对，余量很大：
    #     数字1 汉明 自己 0~2  别家 23~42
    #     数字2 汉明 自己 1~4  别家 14~27
    #     数字3 汉明 自己 0~7  别家 14~31
    #   注意：末行 ######## 是面板下边框被采进来了，因为采/用同一条管线，属于一致信息。
    1: ["01111000", "11111000", "01111000", "00111000",
        "00111000", "00111100", "00111111", "11111111"],
    2: ["01111110", "11100111", "10000111", "00001110",
        "00011100", "00111000", "01111001", "11111111"],
    3: ["01111100", "11100111", "11000111", "00011110",
        "00011111", "00000011", "01110111", "00111110"],
}


def _expand2(rows8):
    """8x8 字符串 -> 16x16（每个字符复制成 2x2）"""
    out = []
    for r in rows8:
        big = "".join(ch * 2 for ch in r)
        out.append(big)
        out.append(big)
    return out


if N == 8:
    # 现场就是 8x8 点阵，直接用原始字库
    TEMPLATES = {d: list(r) for d, r in _TEMPLATES8.items()}
else:
    TEMPLATES = {d: _expand2(r) for d, r in _TEMPLATES8.items()}


def _tpl_bits(rows):
    v = 0
    for i, row in enumerate(rows):
        for j, ch in enumerate(row):
            if ch == '1':
                v |= 1 << (i * N + j)
    return v


TPL = {d: _tpl_bits(r) for d, r in TEMPLATES.items()}

# 每个数字模板的点亮格数（用于"格数合理性"检查）
_ON_CNT = {d: sum(1 for ch in "".join(r) if ch == '1') for d, r in TEMPLATES.items()}


def _bit(v, i, j):
    return (v >> (i * N + j)) & 1


def _hamming(img, t, dx, dy):
    d = 0
    for i in range(N):
        si = i + dy
        for j in range(N):
            sj = j + dx
            tv = _bit(t, si, sj) if (0 <= si < N and 0 <= sj < N) else 0
            if _bit(img, i, j) != tv:
                d += 1
    return d


def _best_dist(img, t):
    best = _hamming(img, t, 0, 0)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx or dy:
                d = _hamming(img, t, dx, dy)
                if d < best:
                    best = d
    return best


def _dilate4(v):
    o = v
    for i in range(N):
        for j in range(N):
            if _bit(v, i, j):
                for di, dj in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    ni, nj = i + di, j + dj
                    if 0 <= ni < N and 0 <= nj < N:
                        o |= 1 << (ni * N + nj)
    return o


def _erode4(v):
    o = 0
    for i in range(N):
        for j in range(N):
            if not _bit(v, i, j):
                continue
            ok = True
            for di, dj in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                ni, nj = i + di, j + dj
                if 0 <= ni < N and 0 <= nj < N and not _bit(v, ni, nj):
                    ok = False
                    break
            if ok:
                o |= 1 << (i * N + j)
    return o


_FAT = {d: _dilate4(t) for d, t in TPL.items()}
_THIN = {d: _erode4(t) for d, t in TPL.items()}

# ---------------------------------------------------------------------------
# 模板匹配的性能优化（2026-11-25 实测：原来这里吃掉 82ms/帧）
#
# 原始写法是"每次比较都现场算汉明距离"：
#   3 个数字 × 3 套胖瘦 × 9 种平移 = 81 次 × 每轮 64 格 × 每格 2 次函数调用
#   ≈ 一万次 Python 函数调用/帧 -> 在 SG2002 单核 1GHz 上就是 80 毫秒。
#
# 现在改成：**启动时**把所有平移 + 胖瘦组合预算成 81 个 64 位整数，
# 运行期只做 81 次 (异或 + popcount)，是一万次调用的千分之一。
# ---------------------------------------------------------------------------
_SHIFTS = [(dx, dy) for dy in (-1, 0, 1) for dx in (-1, 0, 1)]


def _shift_bits(v, dx, dy):
    """把 64 位图样按 (dx,dy) 平移，越界位按"灭"算（和原实现的语义一致）。"""
    if dx == 0 and dy == 0:
        return v
    out = 0
    for i in range(N):
        si = i + dy
        if si < 0 or si > N - 1:
            continue
        row = (v >> (si * N)) & ((1 << N) - 1)
        for j in range(N):
            sj = j + dx
            if 0 <= sj < N and ((row >> sj) & 1):
                out |= 1 << (i * N + j)
    return out


# 预算表：{数字: [81 个平移/胖瘦变体的 64 位整数]}
_DIST_TABLE = {}
for _d in (1, 2, 3):
    _lst = []
    for _base in (TPL[_d], _FAT[_d], _THIN[_d]):
        for (_dx, _dy) in _SHIFTS:
            _lst.append(_shift_bits(_base, _dx, _dy))
    _DIST_TABLE[_d] = _lst

# popcount：Python 3.10+ 有 int.bit_count()，老版本退回 bin().count()
if hasattr(int, "bit_count"):
    def _popcount(x):
        return x.bit_count()
else:
    def _popcount(x):
        return bin(x).count("1")


# ------------------------------- 协议 ---------------------------------------
VER = 0x01
T_ROUTE, T_LIGHT, T_HEART = 0x10, 0x11, 0x12

# 视觉软件主版本号：改了识别链路/发送逻辑就 +1（和 C++ 的 VU_SW_VER 保持一致）
SW_VER = 2

# 心跳 state 字节的位定义（协议 V1.0 第 3.3 节，其余位是"预留"，这里用高位带版本）
#   bit0     1 = 在线
#   bit1     1 = fps 字段有效
#   bit2..4  软件主版本号 0~7
#   bit5..7  预留 0
STATE_ONLINE = 0x01
STATE_FPS_OK = 0x02


def heart_state(online, fps_ok, sw_ver=SW_VER):
    return ((STATE_ONLINE if online else 0)
            | (STATE_FPS_OK if fps_ok else 0)
            | ((sw_ver & 0x07) << 2))


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def build(typ, data):
    body = bytes([VER, typ, len(data)]) + bytes(data)
    return b"\xAA\x55" + body + bytes([crc8(body)])


class Sender(object):
    def __init__(self, dev, baud):
        self.dev = None
        self.seq = 0
        self.sent = 0
        if not dev:
            print("[uart] no dev configured, dry-run")
            return
        try:
            from maix import uart
            self.dev = uart.UART(dev, baud)
            print("[uart] open", dev, baud)
        except Exception as e:
            print("[uart] open failed:", e)
            print("[uart] fallback to dry-run (check /dev/ttyS0 pins)")

    def next_seq(self):
        s = self.seq
        self.seq = (self.seq + 1) & 0xFF
        return s

    def send(self, typ, data):
        f = build(typ, data)
        if self.dev is not None:
            try:
                self.dev.write(f)
            except Exception as e:
                print("[uart] write err:", e)
                self.dev = None
        self.sent += 1
        return f


# ------------------------------- 核心算法 -----------------------------------
# 图像 -> numpy 的兼容层
# ---------------------------------------------------------------------------
# 现场实测（2026-11-25）：MaixCAM Lite 上这版固件的 Image **没有 to_numpy()**，
# 直接调用会 AttributeError；只能 to_bytes()。所以这里做两条路：
#   1) to_numpy()              —— 新固件有
#   2) to_bytes() + frombuffer  —— **你的板子走这条**（启动时会打印确认）
# 两条都不行就返回 None，由调用方跳过这一帧（不会崩）。
# 注：曾经还写过 get_pixel 逐点兜底，但 320x240 逐点读要几秒，等于不可用，
#     而且从来没有真正跑在目标固件上，已删除。
_CONV_PATH = None


def _try_array(img):
    """只尝试"整图转数组"的两条路；都不行返回 None。"""
    global _CONV_PATH
    fn = getattr(img, "to_numpy", None)
    if fn is not None:
        try:
            a = np.asarray(fn())
            if a.ndim in (2, 3) and a.size > 0:
                _CONV_PATH = "to_numpy"
                return a
        except Exception as e:
            print("[img] to_numpy 失败:", e)

    fn = getattr(img, "to_bytes", None)
    if fn is not None:
        try:
            raw = fn()
            a = np.frombuffer(raw, dtype=np.uint8)
            h, w = img.height(), img.width()
            if a.size == h * w * 3:
                _CONV_PATH = "to_bytes(rgb)"
                return a.reshape(h, w, 3)
            if a.size == h * w * 4:
                _CONV_PATH = "to_bytes(rgba)"
                return a.reshape(h, w, 4)[:, :, :3]
        except Exception as e:
            print("[img] to_bytes 失败:", e)
    return None


# ---------------------------------------------------------------------------
# 自动定位点阵阵列（2026-11-25 加，取代"手写 ROI"）
#
# 现场实测（real1.jpg，8x8 白灯珠 + 红色辉光）：
#   灯珠是白的   -> v≈238, sat≈53
#   辉光是红的   -> v≈130, sat≈130
# 所以「够亮 且 低饱和」= 灯芯，取它们的 min/max 外接框就是阵列边界。
# 实测得到 (320,115,140)，8x8 采出来是标准 52 格圆斑（比手工标的还干净）。
#
# 为什么不用别的办法（都试过、都不行）：
#   * 亮度外接框      -> 辉光把框撑大 35%
#   * 投影找 8 个峰    -> 灯珠挨太密，投影是一整坨，只有 4~5 个峰
#   * 格内方差最小     -> 偏爱"平坦无结构"的框
#   * 组间/组内方差    -> 圆斑图案本身分辨不出对齐好坏
# ---------------------------------------------------------------------------
def frame_to_array(img):
    a = _try_array(img)
    if a is None:
        return None
    if a.ndim == 2:
        a = np.stack([a, a, a], axis=-1)
    return a[:, :, :3]


def _prep_cells(cells, lum_mode="min"):
    """cells(N,N,3 numpy) -> (lum[N2], rgb[N2]) —— **向量化，不用 Python 循环**。

    亮度怎么取，取决于灯珠什么样（2026-11-25 实测踩坑）：
      "min"  = min(R,G,B)，即"白度"。灯珠 (238,190,185)->185，红辉光 (130,0,20)->0。
               白灯珠 + 彩色辉光的面板必须用这个。用 max 的话辉光的 R=230 和灯珠
               的 R=238 几乎一样，图案分不开（会报 why=contrast）。
      "max"  = max(R,G,B)。灯珠本身是彩色、背景全黑时用（辉光也是彩的）。
      两种都在现场验证过，默认 min（我们的牌是白灯珠）。

    性能（2026-11-29 设备实测）：逐格 Python 循环在 RISC-V 上要几十毫秒，
    改成 numpy 一次算完（min/max 沿最后一维）后几乎为 0。
    返回 list 是给 classify 里的整数运算用的（list 下标索引比 numpy 快）。
    """
    a = np.asarray(cells, dtype=np.float32)
    if a.ndim != 3:
        a = a.reshape(N, N, 3)
    if lum_mode == "min":
        lum_arr = a.min(axis=2)
    elif lum_mode == "avg":
        lum_arr = a.mean(axis=2)
    else:
        lum_arr = a.max(axis=2)
    lum = lum_arr.reshape(-1).tolist()
    flat = a.reshape(-1, 3)
    rgb = [(float(v[0]), float(v[1]), float(v[2])) for v in flat]
    return lum, rgb


def classify(cells, cfg):
    """返回 (route, conf, color, info)。全程纯 Python，不再逐帧调 numpy。"""
    lum, rgb = _prep_cells(cells, cfg.get("lum_mode", "min"))

    s = sorted(lum)
    lo = s[int(N2 * 0.15)]    # ≈15 分位
    hi = s[int(N2 * 0.92)]   # ≈92 分位
    if hi < cfg["min_abs_lum"]:
        return 0, 0.0, 0, {"why": "dark", "hi": hi}
    if hi - lo < cfg["min_contrast"]:
        return 0, 0.0, 0, {"why": "contrast", "hi": hi}

    inv = 1.0 / (hi - lo)
    thr = cfg["on_level"]

    cnt = 0
    img_bits = 0
    for k in range(N2):
        if (lum[k] - lo) * inv >= thr:
            cnt += 1
            img_bits |= 1 << k

    # ---- 判色：只管"有颜色"的格子（辉光/灯体），不管最亮的白芯 ----
    # 这是和"判亮"完全分开的两套像素，混在一起就会像之前那样 color 乱跳。
    sr = sg = sb = 0.0
    nsat = 0
    sat_min = cfg["color_sat"]
    v_min = cfg["color_vmin"]
    for k in range(64):
        r, g, b = rgb[k]
        mx2 = r if r > g else g
        if b > mx2:
            mx2 = b
        mn2 = r if r < g else g
        if b < mn2:
            mn2 = b
        if (mx2 - mn2) >= sat_min and mx2 >= v_min:
            sr += r
            sg += g
            sb += b
            nsat += 1

    color, color_conf = 0, 0.0
    if nsat < 4:
        # 兜底：饱和格太少（画面很暗/颜色很淡）就退化成"全部格子平均"，
        # 否则会因为"一个都没选上"而永远输出 color=0。
        nsat = 0
        sr = sg = sb = 0.0
        for k in range(64):
            r, g, b = rgb[k]
            sr += r
            sg += g
            sb += b
            nsat += 1
    if nsat >= 4:
        R = sr / nsat
        G = sg / nsat
        B = sb / nsat
        sR = R - (G if G > B else B)
        sG = G - (R if R > B else B)
        sY = (R if R < G else G) - B
        if sR >= sG and sR >= sY:
            best, bs = 1, sR
            second = sG if sG > sY else sY
        elif sG >= sY:
            best, bs = 2, sG
            second = sR if sR > sY else sY
        else:
            best, bs = 3, sY
            second = sR if sR > sG else sG
        if bs >= cfg["color_margin"] and (bs - second) >= cfg["color_margin"]:
            color = best
            color_conf = min(1.0, max(0.0, (bs - second) / 200.0)) * 0.4 + 0.6

    # ---- 图案：多阈值投票（★ 2026-12-02 抗过曝"糊格"）----
    #
    #  背景：牌子过曝时，灯珠之间的间隙也被点亮，归一化后大部分格子都超过阈值，
    #        "3" 会采出 on=50/64（正常应 38 左右），结果 2 和 3 打平 12/12 -> 认不出。
    #        实测（11 张真机帧）：把阈值从 0.40 抬到 0.62~0.78，5 张"3"全部以
    #        明显优势判对（3:9 vs 2:14 这种）。
    #
    #  做法：从默认阈值开始，逐档往上抬；**第一个能通过全部判据的档位就采用**。
    #        正常帧在默认档就通过（不会被动到），只有糊帧才升到高阈值。
    info = {"on": cnt, "h1": -1, "h2": -1, "bits": img_bits}

    thr_list = [thr]
    for t in (0.55, 0.62, 0.70, 0.78):
        if t > thr + 1e-6:
            thr_list.append(t)

    fallback = None
    chosen = None
    for t in thr_list:
        c2 = 0
        b2 = 0
        for k in range(N2):
            if (lum[k] - lo) * inv >= t:
                c2 += 1
                b2 |= 1 << k
        if c2 == 0:
            continue

        per = {}
        for d in (1, 2, 3):
            best = 65
            for tt in _DIST_TABLE[d]:
                cc = _popcount(b2 ^ tt)
                if cc < best:
                    best = cc
            per[d] = best

        order = sorted(per.items(), key=lambda kv: kv[1])
        (d_a, h_a), (d_b, h_b) = order[0], order[1]
        cand = {"thr": t, "cnt": c2, "bits": b2, "d1": d_a, "h1": h_a,
                "d2": d_b, "h2": h_b, "per": per}
        if fallback is None:
            fallback = cand

        # 判据（和原来一致，逐档试）
        if c2 / float(N2) > cfg["max_on_ratio"]:
            continue
        if h_a > cfg["max_hamming"] * N2 // 64:
            continue
        if h_b - h_a < max(1, cfg["min_margin"] * N2 // 64):
            continue
        base_cnt = _ON_CNT.get(d_a, N2 // 3)
        if abs(c2 - base_cnt) > max(8, int(0.32 * base_cnt)):
            continue
        chosen = cand
        break

    if chosen is None:
        # 一档都没通过：用 fallback 报出最接近失败的那个原因，方便现场调参
        f = fallback if fallback is not None else {
            "thr": thr, "cnt": cnt, "bits": img_bits, "d1": 0, "h1": -1,
            "d2": 0, "h2": -1, "per": {}}
        info.update({"on": f["cnt"], "h1": f["h1"], "h2": f["h2"],
                     "bits": f["bits"], "per": f["per"],
                     "d1": f["d1"], "thr": f["thr"]})
        if f["cnt"] == 0:
            info["why"] = "dark"
        elif f["cnt"] / float(N2) > cfg["max_on_ratio"]:
            info["why"] = "blob"
        elif f["h1"] < 0 or f["h1"] > cfg["max_hamming"] * N2 // 64:
            info["why"] = "far"
        else:
            base_cnt = _ON_CNT.get(f["d1"], N2 // 3)
            if abs(f["cnt"] - base_cnt) > max(8, int(0.32 * base_cnt)):
                info["why"] = "count"
            else:
                info["why"] = "tie"
        return 0, 0.0, color, info

    d1 = chosen["d1"]
    h1 = chosen["h1"]
    h2 = chosen["h2"]
    cnt = chosen["cnt"]
    info.update({"on": cnt, "h1": h1, "h2": h2, "bits": chosen["bits"],
                 "per": chosen["per"], "d1": d1, "thr": chosen["thr"]})

    conf = (1.0 - h1 / float(N2)) * (0.70 + 0.30 * min(1.0, (h2 - h1) / 8.0))
    info["why"] = "ok"
    return d1, min(1.0, conf), color, info


def grid_ascii(cells, cfg):
    lum, _ = _prep_cells(cells, cfg.get("lum_mode", "min"))
    s = sorted(lum)
    lo, hi = s[int(N2 * 0.15)], s[int(N2 * 0.92)]
    d = (hi - lo) if (hi - lo) > 1.0 else 1.0
    lines = []
    on_cnt = 0
    for i in range(N):
        bits = []
        nums = []
        for j in range(N):
            z = (lum[i * N + j] - lo) / d
            z = 0.0 if z < 0.0 else (1.0 if z > 1.0 else z)
            b = z >= cfg["on_level"]
            if b:
                on_cnt += 1
            bits.append("#" if b else ".")
            nums.append("%3.0f" % (z * 9.0))
        lines.append("    " + "".join(bits) + "   " + " ".join(nums))
    return "\n".join(lines), on_cnt


# ------------------------------- 主程序 -------------------------------------
class RouteLatch(object):
    def __init__(self, need):
        self.need = need
        self.last = 0
        self.hits = 0
        self.locked = 0

    def feed(self, route, conf):
        if route in (1, 2, 3) and conf >= 0.55:
            if route == self.last:
                self.hits += 1
            else:
                self.last = route
                self.hits = 1
            if self.hits >= self.need:
                self.locked = route
                return route
        else:
            self.last = 0
            self.hits = 0
        return self.locked


def _frame_array(img):
    """一帧 -> (图像数组, 积分图)。拿不到返回 (None, None)。"""
    a = _try_array(img)
    if a is None:
        return None, None
    if a.ndim == 2:
        a = np.stack([a, a, a], axis=-1)
    a = a[:, :, :3].astype(np.float32)
    ii = np.zeros((a.shape[0] + 1, a.shape[1] + 1, 3), np.float32)
    ii[1:, 1:] = a.cumsum(0).cumsum(1)
    return a, ii


def cells_from_img(img, box):
    """已知框 -> 设备端 crop+resize(小图) -> 转字节 -> **一次性向量化**求 N×N 块均值。

    ★ 采样方式必须和生成模板时一致：整块平均（不是中心采样）。
    ★ 性能（2026-11-29 设备实测，这是最大的一处优化）：
        crop+resize(64)+to_bytes = 33.4 ms（转换本身不贵）
        但用 Python 循环逐格 mean() = **40~90 ms**！RISC-V 上 numpy 的单次
        调用开销很大，64 次就是灾难。
        改成一次 reshape + mean(axis=(1,3)) 之后，numpy 部分几乎为 0。
    """
    x, y, w, h = box
    S = N * 8                      # 64 -> 每格 8x8 像素
    try:
        small = img.crop(x, y, w, h).resize(S, S)
    except Exception:
        return None
    a = _try_array(small)
    if a is None:
        return None
    if a.ndim == 2:
        a = np.stack([a, a, a], axis=-1)
    if a.ndim != 3 or a.shape[0] != S or a.shape[1] != S:
        return None
    a = a[:, :, :3].astype(np.float32)
    k = S // N
    # (S,S,3) -> (N,k,N,k,3) -> 对两个 k 维求均值 -> (N,N,3)，一次搞定
    return a.reshape(N, k, N, k, 3).mean(axis=(1, 3))


def _geom_ok(box, cfg):
    """方案3：几何自检——形状/尺寸不像灯牌阵列的候选直接否掉。

    依据（15 张真机参考帧实测）：
      阵列尺寸 w 65~76 px、h 82~90 px
      长宽比 w/h 0.73~0.89
    所以给一个宽松但能挡住消防栓之类杂物的范围。
    """
    if box is None:
        return False
    x, y, w, h = box
    if w < cfg["geo_min_side"] or h < cfg["geo_min_side"]:
        return False
    if w > cfg["geo_max_side"] or h > cfg["geo_max_side"]:
        return False
    ar = float(w) / float(max(1, h))
    if ar < cfg["geo_ar_lo"] or ar > cfg["geo_ar_hi"]:
        return False
    return True


def _similar(a, b, tol=0.45):
    """两个框是不是同一个目标（中心距离 + 尺寸都在容差内）。"""
    if a is None or b is None:
        return False
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    acx, acy = ax + aw / 2.0, ay + ah / 2.0
    bcx, bcy = bx + bw / 2.0, by + bh / 2.0
    scale = max(8.0, max(aw, ah, bw, bh))
    if abs(acx - bcx) > tol * scale or abs(acy - bcy) > tol * scale:
        return False
    if abs(aw - bw) > tol * scale * 1.6 or abs(ah - bh) > tol * scale * 1.6:
        return False
    return True


def _bits_of(cells, cfg):
    """把 cells 转成 64 位图样（和 classify 同一套判亮规则）。"""
    lum, _ = _prep_cells(cells, cfg.get("lum_mode", "max"))
    st = sorted(lum)
    lo, hi = st[int(N2 * 0.15)], st[int(N2 * 0.92)]
    d = (hi - lo) if (hi - lo) > 1.0 else 1.0
    v = 0
    for k in range(N2):
        if (lum[k] - lo) / d >= cfg["on_level"]:
            v |= 1 << k
    return v


def capture_word(cells, tag=""):
    """把当前这一帧的 8x8 图样打成"可直接粘贴的模板"。

    用法（**这是让你自己的牌子教字模，不用我猜**）：
      1) 顶部 DEBUG_CAPTURE = False，跑起来
      2) 让牌子显示 1，等日志里出现 CAPTURE，把那行抄下来
      3) 换 2、再换 3，各抄一行
      4) 把三行贴到本文件顶部的 TEMPLATES 里（覆盖原来的），删掉旧模板
    这样模板和你的实物字库严格一致，避开"字体不一样"这个坑。
    """
    lum, _ = _prep_cells(cells, CFG.get("lum_mode", "max"))
    st = sorted(lum)
    lo, hi = st[int(N2 * 0.15)], st[int(N2 * 0.92)]
    d = (hi - lo) if (hi - lo) > 1.0 else 1.0
    bits = []
    rows = []
    for i in range(N):
        s = ""
        for j in range(N):
            z = (lum[i * N + j] - lo) / d
            on = z >= CFG["on_level"]
            s += "1" if on else "0"
            if on:
                bits.append((i, j))
        rows.append(s)
    print("[CAPTURE%s] 把下面两行贴进 TEMPLATES：" % tag)
    print('    "%s",  # %d 格' % ('", "'.join(rows), len(bits)))
    print("[CAPTURE] 图案：")
    for r in rows:
        print("    " + r.replace("1", "#").replace("0", "."))


def _two_stage_locate(a, cfg, div=1, anchor=None):
    """两级定位（**与生成模板时同一套判据**），但用"粗到细 + 整数运算"加速。

    为什么要改（2026-11-29 设备实测）：
      原写法在 320x240 上做 8~10 次全图 numpy 运算（float32 + min/max/sat/red
      + 三次比较 + nonzero + percentile），单次 **121.7ms**，把帧率压到 6.9fps。
      现在：粗定位在 1/2 缩略图上找红色面板（像素少 4 倍，且全程 int16），
            精定位只在面板那个小裁剪区里算白度+阈值（约 1 万像素）。
      精度不变（精定位仍按原分辨率算），耗时目标 ~10ms。

    anchor: 上一帧的框（小图坐标）。给了就只在它附近搜（方案1 窗口门控）。
    返回 (x,y,w,h) 或 None（**不强制正方形**，数字阵列本来就非等比）。
    """
    H, W = a.shape[:2]
    if H < 16 or W < 16:
        return None

    # ---------------- 粗定位：1/2 缩略图找"红色面板" ----------------
    s = 2 if (H >= 128 and W >= 128) else 1
    b = a[::s, ::s]
    bh, bw = b.shape[:2]

    R = b[:, :, 0].astype(np.int16)
    G = b[:, :, 1].astype(np.int16)
    B = b[:, :, 2].astype(np.int16)
    red = R - np.maximum(G, B)                       # 红色优势
    mxb = np.maximum(R, np.maximum(G, B))
    mnb = np.minimum(R, np.minimum(G, B))
    m1 = (red >= 80) & ((mxb - mnb) >= 90) & (mxb >= 120)

    # 方案1：有 anchor 就只在它附近搜（窗口门控）
    win = None
    if anchor is not None and cfg["search_window"] > 0:
        ax, ay, aw, ah = anchor
        f = cfg["search_window"]
        ex = int(aw * (f - 1.0) / 2.0) + 4
        ey = int(ah * (f - 1.0) / 2.0) + 4
        win = (max(0, ax - ex), max(0, ay - ey),
               min(bw, ax + aw + ex), min(bh, ay + ah + ey))

    cands = []
    if win is not None:
        mw = np.zeros_like(m1)
        mw[win[1]:win[3], win[0]:win[2]] = True
        cands.append(m1 & mw)
    cands.append(m1)

    for m_use in cands:
        if int(m_use.sum()) < max(12, cfg["loc_min_px"] // (div * div * s * s)):
            continue
        ys, xs = np.nonzero(m_use)
        cx = int(np.median(xs))
        cy = int(np.median(ys))
        lim = max(20, min(bh, bw) // 3)
        keep = (np.abs(xs - cx) < lim) & (np.abs(ys - cy) < lim)
        xs, ys = xs[keep], ys[keep]
        if len(xs) < 8:
            continue
        px0 = max(0, min(W - 2, int(xs.min()) * s))
        py0 = max(0, min(H - 2, int(ys.min()) * s))
        px1 = max(px0 + 2, min(W, int(xs.max()) * s + s))
        py1 = max(py0 + 2, min(H, int(ys.max()) * s + s))

        # ---------------- 精定位：只在面板裁剪区里找白色灯珠 ----------------
        crop = a[py0:py1, px0:px1]
        if crop.size < 200:
            continue
        mnc = np.minimum(np.minimum(crop[:, :, 0], crop[:, :, 1]), crop[:, :, 2])
        flat = mnc.reshape(-1)
        if flat.size > 20000:                # 太大就抽样算分位，省时间
            smp = flat[::(flat.size // 20000 + 1)]
        else:
            smp = flat
        th = max(200.0, float(np.percentile(smp, 96)))
        m = mnc >= th
        if int(m.sum()) < 24:
            th = float(np.percentile(smp, 92))
            m = mnc >= th
        if int(m.sum()) < 10:
            continue
        ys2, xs2 = np.nonzero(m)
        dx0 = px0 + int(xs2.min())
        dy0 = py0 + int(ys2.min())
        dx1 = px0 + int(xs2.max())
        dy1 = py0 + int(ys2.max())
        w = dx1 - dx0 + 1
        h = dy1 - dy0 + 1
        if w < cfg["loc_min_side"] // max(1, div) or h < cfg["loc_min_side"] // max(1, div):
            continue

        # ★ 2026-12-02 【关键修复】尺寸上限，挡掉"锁到一大片红墙/门框"
        #   现场实测：真牌子在 1280x960 里只有 55~90 像素宽，
        #   而画面中间那片红色门框有 350~450 像素宽 —— 老版本没有上限，
        #   于是把门框当成了牌子，框 362x268、409x374，采出来全是糊的。
        #   这个上限和 geo_max_side(170) 对齐：超过它一定不是牌子。
        if w > cfg["geo_max_side"] // max(1, div) or h > cfg["geo_max_side"] // max(1, div):
            continue

        # ★ 2026-12-02：白像素占比合理性检查 —— 一句话解决"锁到红挡板 / 锁到过曝糊块"
        #   真牌子：白灯珠占阵列框 12%~88%
        #   过曝糊块：整块发白 -> 占比 >0.88 -> 拒（这种采出来是实心块，不可能认对）
        #   红色挡板/红墙：几乎没有白 -> 占比 <0.12 -> 拒
        n_white = int(m.sum())
        frac = float(n_white) / float(max(1, w * h))
        if frac < cfg["dot_white_min"] or frac > cfg["dot_white_max"]:
            continue
        return (dx0, dy0, w, h)
    return None


# =============================================================================
#  ★ 2026-12-02 新定位：直接在图上找"白点最密的那一小块"
#
#  为什么换掉"先找红面板、再找白点"：
#    现场那片红色门框有 350~450 像素宽，真牌子只有 55~90 像素。
#    一级定位把门框当成了面板，二级在大范围里找白点（吊灯、反光全是白的），
#    白点的外接框被撑到 400 像素 —— 采出来当然是糊的，而且会恶性循环锁死。
#
#  现在的做法（div=4 时整图 320x240，很快）：
#    1. 白度 mnc = min(R,G,B)，取高分位阈值 -> 白点掩膜（灯珠是近白色）
#    2. 用**积分图**在所有"牌子大小"的窗口里找白点最多的那个
#    3. 在那个窗口内取白点的紧外接框
#    4. 尺寸 / 白占比合理性检查（挡掉糊块和红墙）
#
#  这一步不做颜色判断，所以不会被红色门框带偏。
# =============================================================================
# =============================================================================
#  ★ 2026-12-12 新增：数码牌形状校验收口
#
#  背景（现场事故）：相机对着天花板/窗户（**画面里根本没有号码牌**），
#  程序却认出了"3"并锁死路线，直接把错的路线发给了电控。
#  日志里定位框是 (512,232,168,96) —— 宽 168 正好等于搜索窗宽度，
#  说明白点把整个窗填满了，是一大片亮的东西，不是牌子。
#
#  用真机数据定出两条能分开的判据（25 张真牌子 vs 66 张无牌帧）：
#
#    判据            真牌子          误报·长条      误报·圆灯(灯牌)
#    长宽比          0.73~1.05       1.91~3.64      0.98~1.03
#    实心度(*1)      0.000~0.382     0.000~0.384    0.762~0.796
#
#    (*1) 实心度 = 白点掩膜腐蚀 1 像素后剩余白 / 原白。
#         真牌子是**离散点阵**，腐蚀后几乎全没；灯牌是**实心圆盘**，腐蚀后还在。
#
#  所以：
#    长宽比 > panel_ar_max   -> 不是 8x8 点阵（长条）
#    实心度 > panel_solid_max -> 实心块（灯牌/过曝糊块）
# =============================================================================
def _panel_shape_ok(img, box, cfg):
    """对任意定位器给出的**全帧坐标框**做最后一道"像不像数码牌"的校验。

    注意：必须在**全分辨率裁剪**上算 —— 缩小图(div=4)上灯珠只有 2~3 像素，
    腐蚀 3 次会把点阵整个吃掉，判据就失效了（2026-12-12 踩过）。
    """
    x, y, w, h = box
    if w < 8 or h < 8:
        return False

    # ① 长宽比：8x8 点阵近似正方。真牌子实测 0.73~1.05；误报的长条 1.9~3.6
    ar = float(w) / float(max(1, h))
    if ar < cfg["panel_ar_min"] or ar > cfg["panel_ar_max"]:
        return False

    # ② 实心度：在全分辨率裁剪上腐蚀 3 像素
    try:
        crop_img = img.crop(x, y, w, h)
        a = _try_array(crop_img)
    except Exception:
        return False
    if a is None or a.ndim != 3 or a.size < 48:
        return False

    mn = a[:, :, :3].astype(np.int16).min(axis=2)
    flat = mn.reshape(-1)
    try:
        th = max(200.0, float(np.percentile(flat, 99)))
    except Exception:
        return False
    m = mn >= th
    n = int(m.sum())
    if n < 12:
        return False

    e = m
    for _ in range(3):
        e = (e & np.roll(e, 1, 0) & np.roll(e, -1, 0) &
             np.roll(e, 1, 1) & np.roll(e, -1, 1))
    sol = float(e.sum()) / float(n)
    # 真牌子（离散点阵）实测 0~0.38；灯牌（实心圆盘）0.76~0.80
    return sol <= cfg["panel_solid_max"]


def locate_by_dots(img, cfg, div=4):
    """返回全帧坐标 (x,y,w,h) 或 None。"""
    W, H = img.width(), img.height()
    if div <= 0:
        div = max(1, max(W // 320, H // 240))
    sw = max(32, W // div)
    sh = max(32, H // div)
    try:
        small = img.resize(sw, sh)
    except Exception:
        return None
    a = _try_array(small)
    if a is None or a.ndim != 3:
        return None

    A = a[:, :, :3].astype(np.int16)
    mnc = A.min(axis=2)                     # 白度：白灯珠 ~250，红光底 ~40
    flat = mnc.reshape(-1)
    step = max(1, flat.size // 20000)
    th = max(200.0, float(np.percentile(flat[::step], 99)))
    m = mnc >= th
    n_white = int(m.sum())
    if n_white < 12:
        return None

    # 窗口 = 牌子的最大合理边长（全帧像素 -> 小图像素）
    win = max(8, int(cfg["geo_max_side"] // div))
    win = min(win, min(sh, sw))
    stride = max(2, win // 5)

    # 积分图：窗口白点数 = 四个角加减
    ii = np.zeros((sh + 1, sw + 1), dtype=np.int32)
    ii[1:, 1:] = np.cumsum(np.cumsum(m.astype(np.int32), axis=0), axis=1)

    best_n = -1
    best_xy = None
    ys_grid = range(0, max(1, sh - win + 1), stride)
    xs_grid = range(0, max(1, sw - win + 1), stride)
    for y0 in ys_grid:
        y1 = min(sh, y0 + win)
        row_ii = ii[y1]
        row_ii0 = ii[y0]
        for x0 in xs_grid:
            x1 = min(sw, x0 + win)
            n = int(row_ii[x1] - row_ii0[x1] - row_ii[x0] + row_ii0[x0])
            if n > best_n:
                best_n = n
                best_xy = (x0, y0)
    if best_xy is None or best_n < 8:
        return None

    # 在这个窗口内取白点的紧外接框
    wx0, wy0 = best_xy
    wx1 = min(sw, wx0 + win)
    wy1 = min(sh, wy0 + win)
    sub = m[wy0:wy1, wx0:wx1]
    ys2, xs2 = np.nonzero(sub)
    if len(xs2) < 8:
        return None
    dx0 = wx0 + int(xs2.min())
    dx1 = wx0 + int(xs2.max())
    dy0 = wy0 + int(ys2.min())
    dy1 = wy0 + int(ys2.max())
    w = dx1 - dx0 + 1
    h = dy1 - dy0 + 1

    # ---- 合理性检查 ----
    lo = max(4, cfg["loc_min_side"] // div)
    hi = max(lo, cfg["geo_max_side"] // div)
    if w < lo or h < lo:
        return None
    if w > hi or h > hi:
        return None
    frac = float(len(xs2)) / float(max(1, w * h))
    if frac < cfg["dot_white_min"] or frac > cfg["dot_white_max"]:
        return None

    # 回到全帧坐标
    x = dx0 * div
    y = dy0 * div
    ww = w * div
    hh = h * div
    x = max(0, min(W - 1, x))
    y = max(0, min(H - 1, y))
    ww = max(4, min(W - x, ww))
    hh = max(4, min(H - y, hh))
    return (x, y, ww, hh)


def locate_from_small(img, cfg, div=4, anchor=None):
    """在**缩小图**上做两级定位，返回全帧坐标 (x,y,w,h) 或 None。

    anchor 是上一帧的框（全帧坐标）。给了就只在它附近搜（方案1）。

    为什么不在全帧上做（2026-11-28 实测教训）：
      全帧 img.to_bytes() 在 SG2002 上要 **200~400 毫秒**，一帧就把帧率打到 2~5。
      先 img.resize(w/div,h/div)（C++ 里做）再 to_bytes，只有几十 KB。
      1280x960 下 div=4 -> 320x240，设备实测 11.4ms。
    """
    W, H = img.width(), img.height()
    if div <= 0:
        div = max(1, max(W // 160, H // 120))
    sw = max(32, W // div)
    sh = max(32, H // div)
    try:
        small = img.resize(sw, sh)
    except Exception:
        return None
    a = _try_array(small)
    if a is None or a.ndim != 3:
        return None

    # ★ 2026-12-02：两个定位器取长补短
    #   老的两级定位（红面板 -> 白点）：近距离/大牌子很稳（参考帧 14/15），
    #     但现场会把 350~450 像素宽的红门框当面板 —— 靠下面的尺寸上限挡掉。
    #   新的白点密搜（积分图滑窗）：不依赖红色，门框场景很稳，
    #     但近距离时可能被白色墙面骗走。
    #   策略：**先用老的**，它给的框尺寸合理就用；不合理（或失败）再交给新的。
    lo = max(4, cfg["loc_min_side"] // div)
    hi = max(lo, cfg["geo_max_side"] // div)

    anc = None
    if anchor is not None:
        anc = (anchor[0] // div, anchor[1] // div,
               max(2, anchor[2] // div), max(2, anchor[3] // div))

    box = _two_stage_locate(a, cfg, div, anchor=anc)
    if box is not None:
        bw_, bh_ = box[2], box[3]
        if lo <= bw_ <= hi and lo <= bh_ <= hi:
            # 老定位给的框尺寸合理 -> 采用
            pass
        else:
            box = None

    if box is None:
        try:
            nb = locate_by_dots(img, cfg, div)
        except Exception:
            nb = None
        if nb is None:
            return None
        # ★ 新定位给出的是全帧坐标，形状校验要在**小图坐标系**上做，
        #   所以这里换算回去再校验，校验完直接返回（已经是全帧坐标）。
        if not _panel_shape_ok(img, nb, cfg):
            return None
        return nb

    # ★ 2026-12-12：老定位的框也要过同一道形状校验
    #   现场事故：画面里没有号码牌，却认出了"3"并锁死路线发给了电控。
    #   加上"长宽比 + 实心度"校验后，长条和实心圆盘都会被拒（判 0 = 安全失败）。
    # 老定位的框是小图坐标，先换算成全帧坐标再校验
    box_full = (box[0] * div, box[1] * div, box[2] * div, box[3] * div)
    if not _panel_shape_ok(img, box_full, cfg):
        return None

    x, y, w, h = box
    x *= div
    y *= div
    w *= div
    h *= div
    x = max(0, min(W - 1, x))
    y = max(0, min(H - 1, y))
    w = max(4, min(W - x, w))
    h = max(4, min(H - y, h))
    return (x, y, w, h)


# =============================================================================
#  灯牌判色（0x11）
#  移植自 C++ 的 decideColorBlob，2026-11-29 用 66 张真机帧标定（红28/绿27/黄11）。
#
#  为什么不能"取最亮像素判色"：
#    灯是圆形 LED，**中心过曝纯白**。实测三种颜色的"最亮 15% 像素"都是
#    (25x,25x,25x) 纯白 —— 取最亮永远判成白/没颜色。颜色只在**光晕**上：
#      红 (125, 23, 47)   绿 (33,143, 83)   黄 (158,145, 80)
#
#  做法：
#    1. ROI 缩小 light_div 倍（省时间）
#    2. 掩膜 = 够鲜艳(sat) + 够亮(mx)    —— 白芯 sat≈0 会被挡掉
#    3. 以掩膜像素的中位数为中心开窗，只留窗口内的像素
#       （纯 numpy 做连通域太贵，这样近似"取最大发光块"，实测够用）
#    4. 只对窗口内的像素求平均 RGB，用实测阈值判色
# =============================================================================

def judge_light(img, cfg):
    """返回 (color, conf, area_ratio, box)。
    color: 0 没看见 / 1 红 / 2 绿 / 3 黄；box 是整帧坐标或 None。"""
    x, y, w, h = cfg["light_roi"]
    div = max(1, int(cfg["light_div"]))
    sw = max(8, w // div)
    sh = max(8, h // div)
    try:
        small = img.crop(x, y, w, h).resize(sw, sh)
    except Exception:
        return 0, 0.0, 0.0, None
    a = _try_array(small)
    if a is None or a.ndim != 3:
        return 0, 0.0, 0.0, None

    A = a[:, :, :3].astype(np.int16)
    R = A[:, :, 0]
    G = A[:, :, 1]
    B = A[:, :, 2]
    mx = A.max(axis=2)
    mn = A.min(axis=2)
    sat = mx - mn

    mask = (sat >= cfg["light_sat_min"]) & (mx >= cfg["light_val_min"])
    if int(mask.sum()) < cfg["light_min_px"]:
        return 0, 0.0, 0.0, None

    ys, xs = np.nonzero(mask)
    cy = int(np.median(ys))
    cx = int(np.median(xs))
    lim_y = max(4, int(sh * cfg["light_win"]))
    lim_x = max(4, int(sw * cfg["light_win"]))
    keep = (np.abs(ys - cy) <= lim_y) & (np.abs(xs - cx) <= lim_x)
    ys = ys[keep]
    xs = xs[keep]
    if len(xs) < 10:
        return 0, 0.0, 0.0, None

    mR = float(R[ys, xs].mean())
    mG = float(G[ys, xs].mean())
    mB = float(B[ys, xs].mean())

    rg = mR - mG
    rb = mR - mB
    gr = -rg
    gb = mG - mB
    yb = min(mR, mG) - mB

    color = 0
    margin = 0.0
    if rg >= cfg["red_rg"] and rb >= cfg["red_rb"]:
        color = 1
        margin = min(rg - cfg["red_rg"], rb - cfg["red_rb"])
    elif gr >= cfg["grn_gr"] and gb >= cfg["grn_gb"]:
        color = 2
        margin = min(gr - cfg["grn_gr"], gb - cfg["grn_gb"])
    elif yb >= cfg["yel_b"] and abs(rg) <= cfg["yel_rg_max"]:
        color = 3
        margin = min(yb - cfg["yel_b"], cfg["yel_rg_max"] - abs(rg))

    if color == 0:
        return 0, 0.0, 0.0, None

    area = float(len(xs)) / float(max(1, sw * sh))
    conf = 0.60 + 0.40 * max(0.0, min(1.0, margin / 60.0))

    bx0 = x + int(xs.min()) * div
    by0 = y + int(ys.min()) * div
    bw = (int(xs.max()) - int(xs.min()) + 1) * div
    bh = (int(ys.max()) - int(ys.min()) + 1) * div
    return color, conf, area, (bx0, by0, bw, bh)


def _set_cam_param(cam, names, value, label):
    """不同固件的相机参数方法名不一样，挨个试。"""
    for n in names:
        fn = getattr(cam, n, None)
        if fn is None:
            continue
        try:
            fn(value)
            print("[cam] %s = %s  (via %s)" % (label, value, n))
            return True
        except Exception as e:
            print("[cam] %s via %s 失败: %s" % (label, n, e))
    print("[cam] 这个固件没有 %s 接口，跳过" % label)
    return False


def main():
    try:
        from maix import camera, image, time as mtime
    except Exception:
        print("This script must run on MaixCAM (maix module not found).")
        return 1

    cfg = CFG
    # 命令行参数在 MaixVision 里不生效，所以开关写在文件顶部，这里两者取或
    # ★ 2026-12-13 修 bug：原来是 `DEBUG_SHOW or ("--show" in sys.argv)`，
    #   只要 DEBUG_SHOW=True 就永远开预览，`--show=0` 完全无效
    #   （日志里能看到 show: True，白占内存还有卡死风险）。
    #   现在：--show=0 / --no-show 明确关；--show 明确开；否则用 DEBUG_SHOW。
    show = DEBUG_SHOW
    for _a in sys.argv:
        if _a in ("--show=0", "--no-show", "--noshow"):
            show = False
        elif _a == "--show":
            show = True
    calib = DEBUG_GRID or ("--calib" in sys.argv)
    save_frame = DEBUG_SAVE or ("--save" in sys.argv)
    diag = DEBUG_DIAG or ("--diag" in sys.argv)
    probe = "--probe" in sys.argv

    # 允许命令行覆盖 ROI：--roi=x,y,w,h
    for a in sys.argv:
        if a.startswith("--roi="):
            cfg["roi"] = tuple(int(v) for v in a[6:].split(","))
        if a == "--no-uart":
            cfg["uart_dev"] = None
        if a.startswith("--exp-ms="):
            cfg["cam_exp_us"] = int(float(a[9:]) * 1000)
        if a.startswith("--gain="):
            cfg["cam_gain"] = int(a[7:])
        if a.startswith("--res="):
            w, h = a[6:].lower().split("x")
            cfg["cam_w"], cfg["cam_h"] = int(w), int(h)
        if a.startswith("--show-every="):
            cfg["show_every"] = max(1, int(a[13:]))

    print("=== lbcup panel vision (MaixCAM) ===")
    print("res:", cfg["cam_w"], "x", cfg["cam_h"], " roi:", cfg["roi"], " sw_ver:", SW_VER)
    print("exp_us:", cfg["cam_exp_us"], " gain:", cfg["cam_gain"], " show:", show)

    # 颜色：MaixPy 的 draw_xxx 只认 image.Color 对象，**不能传整数**
    # （传 0x808080 会抛 "incompatible function arguments"，而且是抛在 disp.show 之前，
    #   结果就是一帧都显示不出来 —— 这个坑 2026-11-25 现场踩过）
    _GREEN = getattr(image, "COLOR_GREEN", None)
    _RED = getattr(image, "COLOR_RED", None)
    _YELLOW = getattr(image, "COLOR_YELLOW", None)
    _GRID = getattr(image, "COLOR_BLUE", None) or _GREEN
    _WHITE = getattr(image, "COLOR_WHITE", None) or _GREEN

    # ---- --probe：扫一遍分辨率，测出这块板子"相机本身"最快能跑多少帧 ----
    # MaixCAM Lite（SG2002）的 ISP 只原生支持有限的几个输出尺寸，
    # 不支持时驱动会退回"传感器模式 + 软件缩放"，那会慢一个数量级。
    # 所以这里逐个开、逐个测，用数据挑，而不是猜。
    if probe:
        print("[probe] 逐个分辨率测相机本身的速度（不做任何处理）")
        print("[probe] 每档跑 1.5 秒，看 fps 和 read 耗时\n")
        cand = [(320, 240), (640, 480), (1280, 720), (800, 600), (160, 120), (256, 192)]
        best = None
        for (w, h) in cand:
            c = None
            try:
                try:
                    c = camera.Camera(w, h, image.Format.FMT_RGB888)
                except Exception:
                    c = camera.Camera(w, h)
            except Exception as e:
                print("  %4dx%-4d  打不开: %s" % (w, h, e))
                continue
            if cfg["cam_exp_us"] > 0:
                _set_cam_param(c, ("exposure", "set_exposure", "exp"), cfg["cam_exp_us"], "exposure")
            if cfg["cam_gain"] > 0:
                _set_cam_param(c, ("gain", "set_gain"), cfg["cam_gain"], "gain")

            try:
                for _ in range(3):
                    c.read()          # 预热，丢掉启动阶段的慢帧
            except Exception as e:
                print("  %4dx%-4d  预热失败: %s" % (w, h, e))
                try:
                    c.close()
                except Exception:
                    pass
                continue

            n = 0
            t = time.time()
            f = None
            try:
                while time.time() - t < 1.5:
                    f = c.read()
                    n += 1
            except Exception as e:
                print("  %4dx%-4d  read 出错: %s" % (w, h, e))
            el = time.time() - t
            if n > 0 and f is not None:
                fps = n / el
                print("  %4dx%-4d  fps=%5.1f  read=%6.1fms  实际出图=%dx%d"
                      % (w, h, fps, 1000.0 * el / n, f.width(), f.height()))
                if best is None or fps > best[2]:
                    best = (f.width(), f.height(), fps)
            try:
                c.close()
            except Exception:
                pass
            time.sleep(0.3)

        print("")
        if best:
            print("[probe] 最快的一档: %dx%d  %.1f fps" % best)
            print("[probe] 建议把 CFG 里的 cam_w/cam_h 改成这一档，ROI 按它重标")
        else:
            print("[probe] 一档都没测成功，把上面的报错发出来")
        return 0

    # ---- 打开相机：失败就自动降级 ----
    # 为什么需要（2026-11-29 现场遇到过）：1280x960 RGB888 每帧 3.7MB，
    # MaixCAM 的 ION 连续内存有限；被别的进程占过之后会开不起来：
    #   IOCTL_VB_CMD - vb_ioctl_create_pool NG / mmf add vi channel failed
    # 比赛现场绝不能因为这个起不来，所以按"分辨率从高到低"挨个试。
    # 注意：降到 1280x720 时灯珠节距只有 8.5px（1280x960 是 11.4px），
    #       识别率会下降——能在日志里看到警告，就知道要重启板子了。
    want_w, want_h = cfg["cam_w"], cfg["cam_h"]
    cands = [(want_w, want_h)]
    for wh in ((1280, 960), (1280, 720), (640, 480)):
        if wh != (want_w, want_h):
            cands.append(wh)

    cam = None
    used = None
    last_err = None
    for (w, h) in cands:
        try:
            cam = camera.Camera(w, h, image.Format.FMT_RGB888)
            used = (w, h)
            break
        except Exception as e1:
            last_err = e1
        try:
            cam = camera.Camera(w, h)
            used = (w, h)
            break
        except Exception as e2:
            last_err = e2
        print("[cam] %dx%d 打不开，试下一档... (%s)" % (w, h, last_err))

    if cam is None:
        print("camera open failed:", last_err)
        print("[cam] 所有分辨率都开不起来 —— 相机板 ION 连续内存被占满，")
        print("[cam] 请**拔掉电源线**（不是点停止），等 5 秒再上电。")
        return 1

    if used != (want_w, want_h):
        cfg["cam_w"], cfg["cam_h"] = used
        print("[cam] ⚠ 已降级到 %dx%d（配置是 %dx%d）" % (used[0], used[1], want_w, want_h))
        print("[cam] ⚠ 这个档位灯珠节距更小、识别率会下降；有空请给板子断电重启")

    # ---- 预览初始化：**必须超时保护** ----
    #  ★ 2026-12-12 现场踩坑：接上电控后跑脚本，日志停在 `wdrLEOnly:1` 就没了，
    #    `[SAMPLE_COMM_VO_StartChn]` 和 `[uart] open` 都没出现 —— 卡死在 display.Display()。
    #    原因：上一次进程被强停后，屏幕背光 PWM（pwm 10）没释放，
    #    display 初始化会**阻塞**（不是抛异常），所以 try/except 救不了，
    #    连后面的串口都开不起来，主控一个字节都收不到。
    #
    #  对策：放到后台线程里初始化，等 3 秒还没好就放弃预览继续跑。
    #        这样即使显示挂了，识别和发帧照常工作（比赛本来也不需要屏幕）。
    disp = None
    if show:
        import threading
        _box = {}

        def _open_display():
            try:
                from maix import display
                _box["d"] = display.Display()
            except Exception as e:      # noqa: BLE001
                _box["err"] = e

        _th = threading.Thread(target=_open_display)
        _th.daemon = True
        _th.start()
        _th.join(3.0)

        if _th.is_alive():
            print("[show] ⚠ 显示初始化超时 3 秒，已跳过预览继续运行")
            print("[show]   多半是上次进程残留占着背光 PWM(pwm 10)")
            print("[show]   解决：拔电源线等 5 秒；比赛建议直接 --show=0")
        elif "d" in _box:
            disp = _box["d"]
            print("[show] 预览已开启，每 %d 帧显示一次" % cfg["show_every"])
        else:
            print("[show] 打不开 display:", _box.get("err"))
            print("[show] 可以先用 --save 存帧看效果，或用 --show=0")

    # ---- 曝光控制（2026-12-02 设备实测结论）----
    #  ★ 关键：这版固件的 exposure() **单位不是微秒**，设 2000~20000 全部变成全黑，
    #    等于不能用。真正好用的是 luma() —— 它设"自动曝光的目标亮度"，越小越暗。
    #    现场牌子过曝成一团白时（8x8 点阵结构被烧掉），把它调低就能救回来。
    if cfg["cam_luma_ladder_at_boot"]:
        # 老的"开机逐档试"：慢 1.7 秒，但开机就定好档。默认不用。
        rx, ry, rw, rh = cfg["roi"]
        chosen = None
        for lv in (50, 40, 32, 26, 22, 18, 15, 12):
            if not _set_cam_param(cam, ("luma",), lv, "luma(开机试 %d)" % lv):
                break
            try:
                for _ in range(6):
                    cam.read()
                probe = cam.read()
                box = locate_from_small(probe, cfg, 4)
            except Exception:
                box = None
            if box is None:
                continue
            try:
                a = _try_array(probe.crop(box[0], box[1], box[2], box[3]).resize(64, 64))
                frac = float((a[:, :, :3].min(axis=2) >= 245).mean())
            except Exception:
                continue
            print("[exp] luma=%d -> 牌内过曝 %.1f%%" % (lv, frac * 100.0))
            if frac <= cfg["overexposed_max"]:
                chosen = lv
                break
        cfg["cam_luma"] = chosen if chosen is not None else cfg["luma_start"]
        _set_cam_param(cam, ("luma",), cfg["cam_luma"], "luma(final)")
        print("[exp] ✓ 采用 luma=%d" % cfg["cam_luma"])
    elif cfg["cam_auto_luma"]:
        # ★ 默认路径：开机直接定档，0 额外耗时；运行中按需往下调（见主循环）
        cfg["cam_luma"] = int(cfg["luma_start"])
        _set_cam_param(cam, ("luma",), cfg["cam_luma"], "luma(开机直设)")
        print("[exp] 开机直接 luma=%d（不再逐档试，省 1.7 秒）" % cfg["cam_luma"])
    elif cfg["cam_luma"] > 0:
        _set_cam_param(cam, ("luma",), cfg["cam_luma"], "luma(目标亮度)")

    # 下面两个保留但一般别用（exposure 单位不可用；gain 是数字增益，噪点会变大）
    # 暗环境里自动曝光会把曝光时间拉长（70~80ms），帧率就掉到 10 帧出头。
    if cfg["cam_exp_us"] > 0:
        _set_cam_param(cam, ("exposure", "set_exposure", "exp"), cfg["cam_exp_us"], "exposure(us)")
    if cfg["cam_gain"] > 0:
        _set_cam_param(cam, ("gain", "set_gain"), cfg["cam_gain"], "gain")

    # ---- --probe 已在打开相机之前处理完（见上） ----
        return 0

    sender = Sender(cfg["uart_dev"], cfg["uart_baud"])
    latch = RouteLatch(cfg["latch_frames"])

    last_light_t = 0.0
    last_sent_route = 0
    last_route_t = 0.0
    last_beat_t = 0.0
    last_log_t = 0.0
    lfps = 0.0
    frames = 0
    t_start = time.time()
    cam_info_done = False
    conv_info_done = False
    slow_warn_t = 0.0
    show_n = 0
    show_err = 0
    show_draw_ok = True
    last_snap = 0.0
    last_box = None
    last_cells = None
    last_res = (0, 0.0, 0, {})
    # ---- 灯牌状态（0x11）----
    light_color = 0        # 0 没看见 / 1 红 / 2 绿 / 3 黄
    light_conf = 0.0
    light_area = 0.0       # 发光像素占 light_roi 的比例
    light_box = None       # 灯在整帧里的框（预览用）
    light_seen = 0.0       # 上次看见灯的时刻
    pending_box = None
    confirm_n = 0
    acc_locate = 0.0        # 定位累计耗时（DEBUG_TIMING 用）
    acc_cells = 0.0         # 采样累计耗时
    acc_n = 0
    last_locate = -100000
    last_capture = -100000
    capture_n = 0
    cap_bits = []
    cap_box = None
    cap_stable = 0
    tick = 0
    snap_n = 0
    snap_last = -100000.0
    # 运行中按需降曝光用
    luma_idx = 0
    luma_last_t = -100000.0

    while True:
        t0 = time.time()
        img = cam.read()
        t_read = time.time()

        # ---- 拍照模式：每隔 SNAP_GAP 秒存一张，存满 SNAP_N 张自动退出 ----
        if DEBUG_SNAP and (time.time() - snap_last) >= SNAP_GAP:
            snap_last = time.time()
            name = "/root/snap_%s_%02d.jpg" % (SNAP_TAG, snap_n)
            try:
                img.save(name)
                print("[snap] %s" % name)
            except Exception as e:
                print("[snap] 保存失败:", e)
            snap_n += 1
            if snap_n >= SNAP_N:
                print("[snap] 拍完 %d 张（tag=%s），程序已自动退出" % (snap_n, SNAP_TAG))
                print("[snap] 用 MaixVision 的『设备文件管理器』把 /root/snap_%s_*.jpg 拉下来"
                      % SNAP_TAG)
                return 0

        # ---- 存图模式：存**原始帧** + 框内放大图，然后退出 ----
        # 存到 /root/ 而不是当前目录：/tmp/maixpy_run 每次运行都会被清掉，
        # /root/ 能一直留着，MaixVision 的「设备文件管理器」里直接能看到、能下载。
        if save_frame:
            ts = time.strftime("%m%d_%H%M%S")
            raw = "/root/frame_%s.png" % ts
            ok_raw = False
            try:
                img.save(raw)
                print("[save] 原始帧: %s  (%dx%d)" % (raw, img.width(), img.height()))
                ok_raw = True
            except Exception as e:
                print("[save] 原始帧保存失败:", e)

            # 再存一张"框内放大 4 倍"的图：肉眼就能看清数字长什么样
            try:
                bx = locate_from_small(img, cfg) or tuple(cfg["roi"])
                x, y, w, h = bx
                big = img.crop(x, y, w, h).resize(w * 4, h * 4)
                zoom = "/root/crop_%s.png" % ts
                big.save(zoom)
                print("[save] 框内放大: %s  框=%s" % (zoom, (x, y, w, h)))
            except Exception as e:
                print("[save] 放大图保存失败:", e)

            print("[save] 用 MaixVision 的『设备文件管理器』把 /root/ 下这两个文件下载下来")
            print("[save] 或者直接发我这两张图，我就能精确算 ROI 和网格")
            return 0 if ok_raw else 1

        # 用**实际出图尺寸**裁剪，而不是配置里的值：
        # 有些固件会把 Camera(320,240) 内部跑成 1280x720 再缩放，尺寸对不上
        iw, ih = img.width(), img.height()
        if not cam_info_done:
            cam_info_done = True
            print("[cam] 实际出图 %dx%d  format=%s  has_to_numpy=%s"
                  % (iw, ih, getattr(img, "format", "?"), hasattr(img, "to_numpy")))
            if (iw, ih) != (cfg["cam_w"], cfg["cam_h"]):
                print("[warn] 实际尺寸(%dx%d) 和配置(%dx%d) 不一致，ROI 请按实际尺寸重新标"
                      % (iw, ih, cfg["cam_w"], cfg["cam_h"]))

        # ---- 定位 + 采 8x8 ----
        # proc_every>1 时，中间帧不重新识别，直接沿用上一次结果（省时间提帧率）
        box = last_box
        cells = last_cells
        fresh_digit = False
        route, conf, color, info = last_res

        # ---- 采集模式 ----
        # 默认用自动定位（和比赛运行同一套），但要求框连续稳定才采；
        # 想用固定框就把 capture_auto 改成 False。
        if DEBUG_CAPTURE:
            if cfg["capture_auto"]:
                # 定位不是每帧做：640x480 下整帧相关操作实测 150~235ms，
                # 每 4 帧做一次也只有 8fps。改成按 locate_every 来（默认 10 帧），
                # 平均摊到 15~25ms，帧率能回到 25+。
                if (tick - last_locate) >= cfg["locate_every"]:
                    last_locate = tick
                    b = locate_from_small(img, cfg)
                    if b is not None:
                        # 框的指数平均：漂移是逐步发生的，平均比"取最后一帧"稳
                        if cap_box is None:
                            cap_box = list(b)
                        else:
                            for k in range(4):
                                cap_box[k] = int(cap_box[k] * 0.6 + b[k] * 0.4)
                        if _similar(cap_box, b, tol=0.5):
                            cap_stable += 1
                        else:
                            cap_stable = 0
                box = tuple(cap_box) if cap_box is not None else None
            else:
                box = tuple(cfg["roi"])
                cap_stable = cfg["capture_stable"] + 1

            # 采样前把框外扩一点，防止把笔画边缘切掉
            if box is not None:
                m = cfg["capture_margin"]
                x, y, w, h = box
                w2 = int(w * m)
                h2 = int(h * m)
                box = (max(0, x - (w2 - w) // 2), max(0, y - (h2 - h) // 2), w2, h2)

            cells = cells_from_img(img, box) if box is not None else None
            if cells is not None:
                route, conf, color, info = classify(cells, cfg)
                fresh_digit = True

                # ★ 2026-12-13 运行中按需降曝光（替代开机逐档试，省 1.7 秒启动时间）
                #   牌内亮格数 on 超过 luma_on_high(46) 说明偏亮/过曝；
                #   每 0.5 秒最多降一档，最多降 len(luma_steps) 次。
                #   为什么用 on 判断而不是再裁一次图算过曝：on 是现成的，零额外开销。
                if (cfg["cam_auto_luma"]
                        and not cfg["cam_luma_ladder_at_boot"]
                        and luma_idx < len(cfg["luma_steps"])
                        and info.get("on", 0) > cfg["luma_on_high"]
                        and (time.time() - luma_last_t) > 0.5):
                    lv = cfg["luma_steps"][luma_idx]
                    luma_idx += 1
                    luma_last_t = time.time()
                    _set_cam_param(cam, ("luma",), lv, "luma(牌内偏亮降档)")
                    print("[exp] 牌内 on=%d 偏亮 -> 降到 luma=%d" % (info.get("on", 0), lv))

            # 不稳定就不开始计时：动一下，采样倒计时全部作废
            if cap_stable < cfg["capture_stable"]:
                if tick % 20 == 0:
                    print("[capture] 等待框稳定 %d/%d（动一下就清零）" %
                          (cap_stable, cfg["capture_stable"]))
                last_capture = time.time()
        elif RUN_DIGIT and ((tick % max(1, cfg["proc_every"]) == 0) or last_box is None
                            or info.get("why") != "ok"):
            # ================= 识别路径 ==================
            # 2026-11-29 设备实测的关键发现：
            #   在同一帧设备图像上做**第二次**转换会触发整帧重新转换，
            #   实测 71ms。原来是"resize 定位 + crop 采样"= 两次转换，
            #   所以 fps 卡在 8。
            #   现在：整帧 to_bytes 一次（14ms）→ 定位和采样都在 numpy 数组上做。
            t_a = time.time()

            # 需要重新定位的时机：还没有框 / 当前认不出 / 到了刷新周期
            need = (last_box is None) or (info.get("why") != "ok")
            if need and (tick - last_locate >= cfg["locate_every"]):
                last_locate = tick
                # ★ 方案1：有旧框时只在旧框附近搜（窗口门控），防止锁到别的红色物体
                b2 = locate_from_small(img, cfg, anchor=last_box)
                # ★ 方案3：几何自检，形状/尺寸不像牌子的候选直接扔掉
                if b2 is not None and _geom_ok(b2, cfg):
                    # ★ 方案2：与旧框差异大的候选要连续 confirm_frames 帧一致才采纳
                    if last_box is None or _similar(b2, last_box):
                        last_box = b2
                        pending_box = None
                        confirm_n = 0
                    else:
                        if _similar(b2, pending_box):
                            confirm_n += 1
                        else:
                            pending_box = b2
                            confirm_n = 1
                        if confirm_n >= cfg["confirm_frames"]:
                            last_box = b2
                            pending_box = None
                            confirm_n = 0
                elif b2 is not None:
                    # 几何不合理：清掉待定，避免它靠"连续一致"混进来
                    pending_box = None
                    confirm_n = 0

            t_b = time.time()
            if last_box is not None:
                cells = cells_from_img(img, last_box)
                if cells is not None:
                    route, conf, color, info = classify(cells, cfg)
                    fresh_digit = True
                    box = last_box
            t_c = time.time()
            acc_locate += (t_b - t_a)
            acc_cells += (t_c - t_b)
            last_cells = cells
            last_res = (route, conf, color, info)

        # ---- 灯牌判色（0x11）：和数字完全独立，每帧都跑 ----
        # 灯色判不出来时不清零，但超过 0.3 秒没看见就报 0（避免一直报旧颜色）
        if RUN_LIGHT and (tick % max(1, int(cfg["light_every"]))) == 0:
            lc, lconf, larea, lbox = judge_light(img, cfg)
            if lc:
                light_color = lc
                light_conf = lconf
                light_area = larea
                light_box = lbox
                light_seen = time.time()
            else:
                light_area = 0.0
                light_box = None
                if time.time() - light_seen > 0.3:
                    light_color = 0
                    light_conf = 0.0

        digit_ok = (cells is not None) and (box is not None)
        if not digit_ok:
            latch.feed(0, 0.0)
            # 数字没认出来也要继续报灯色和心跳 —— 这是两个独立功能，
            # 不能因为牌子没看见就把灯色也停了。
            now_l = time.time()
            if now_l - last_light_t >= 1.0 / cfg["light_hz"]:
                last_light_t = now_l
                cc = light_color
                sender.send(T_LIGHT, [cc, int(round(light_conf * 100)) if cc else 0,
                                      4, sender.next_seq()])
            if now_l - last_beat_t >= 1.0 / cfg["heartbeat_hz"]:
                last_beat_t = now_l
                sender.send(T_HEART, [heart_state(True, lfps > 0), int(min(255, lfps))])
            tick += 1
            frames += 1
            acc_n += 1

            # ★ 2026-12-12：没牌子时也必须打状态日志。
            #   原来这里直接 continue，把 1Hz 日志整段跳过了 ->
            #   现场日志看起来"卡死不动"，其实循环在以 ~9fps 跑、灯色和心跳都在发。
            #   加上这段之后，没牌子也能看到 fps / 串口发送帧数。
            if now_l - last_log_t >= 1.0:
                dt = now_l - last_log_t if last_log_t else 1.0
                lfps = frames / dt
                frames = 0
                last_log_t = now_l
                print("fps=%.1f route=0 未锁定 light=%d(%.2f a=%.3f) 无牌子"
                      " | read=%.1fms tx=%d"
                      % (lfps, light_color, light_conf, light_area,
                         (t_read - t0) * 1000.0, sender.sent))

            if disp is not None:
                show_n += 1
                if show_n >= cfg["show_every"]:
                    show_n = 0
                    try:
                        disp.show(img)
                    except Exception:
                        disp = None
            continue

        # ---- 采集模式：每秒打一份样，打满 3 份后自动退出 ----
        # 三份样一致性检查：彼此差超过 8 格说明画面在动/曝光在跳，别急着贴。
        if DEBUG_CAPTURE and (time.time() - last_capture) >= 1.0:
            last_capture = time.time()
            capture_n += 1
            cap_bits.append(_bits_of(cells, cfg))
            capture_word(cells, " #%d" % capture_n)
            print("[capture] 本份来自框 %s（%s）" % (tuple(box),
                  "自动定位" if cfg["capture_auto"] else "固定 roi"))
            if info.get("on", 0) >= 45:
                print("[capture] ⚠ 图案接近满格(on=%d)——框可能只框到了数字的一部分，别贴"
                      % info.get("on", 0))
            if capture_n >= 3:
                d01 = _popcount(cap_bits[0] ^ cap_bits[1])
                d02 = _popcount(cap_bits[0] ^ cap_bits[2])
                d12 = _popcount(cap_bits[1] ^ cap_bits[2])
                if max(d01, d02, d12) > 6:
                    print("[capture] ⚠ 三份样彼此差 %d/%d/%d 格——画面在动或曝光在跳" % (d01, d02, d12))
                    print("[capture]   稳住牌子重跑；差 6 格以内才算有效采集")
                else:
                    print("[capture] ✓ 三份样一致（最大差 %d 格），可以放心贴" % max(d01, d02, d12))
                print("[capture] 采集完成，程序已自动退出")
                return 0
        if not conv_info_done and _CONV_PATH:
            conv_info_done = True
            print("[cam] 图像转换路径:", _CONV_PATH)
        t_conv = time.time()

        latched = latch.feed(route, conf) if fresh_digit else latch.locked
        t_cls = time.time()
        now = t_cls

        # 灯色 20Hz（没看见也发 color=0）
        # 注意：这里发的是**灯牌**的颜色（light_roi 里测的），
        # 不是数字牌面板的颜色 —— 数字牌那边只用来选采样通道。
        if now - last_light_t >= 1.0 / cfg["light_hz"]:
            last_light_t = now
            cc = light_color
            sender.send(T_LIGHT, [cc, int(round(light_conf * 100)) if cc else 0,
                                  4, sender.next_seq()])

        # 新数字确认后立即发送，稳定时按原频率重发
        if latched and (latched != last_sent_route or now - last_route_t >= 1.0 / cfg["route_hz"]):
            last_sent_route = latched
            last_route_t = now
            sender.send(T_ROUTE, [latched, 75, 4, sender.next_seq()])

        # 心跳 1Hz：一帧里同时带 协议版本(帧头 VER) + 软件版本(state 高位) + 帧率(DATA[1])
        if now - last_beat_t >= 1.0 / cfg["heartbeat_hz"]:
            last_beat_t = now
            st = heart_state(True, lfps > 0)
            sender.send(T_HEART, [st, int(min(255, lfps))])

        # ---- 预览：把画面送到屏幕（MaixVision 右上角）----
        # 叠加绘制是"装饰性"的：它失败**绝不能**影响画面本身。
        # 所以绘制放在 try 里，disp.show 放在 try 外面，永远会执行。
        if disp is not None:
            show_n += 1
            if show_n >= cfg["show_every"]:
                show_n = 0
                if show_draw_ok:
                    try:
                        rx, ry, rw, rh = box
                        # ROI 框（= 自动定位到的阵列，或固定框）
                        img.draw_rect(rx, ry, rw, rh, color=_GREEN, thickness=2)
                        # 8x8 网格线：一眼看出 ROI 有没有套准牌子
                        for k in range(1, 8):
                            px = rx + rw * k // 8
                            py = ry + rh * k // 8
                            img.draw_line(px, ry, px, ry + rh, color=_GRID, thickness=1)
                            img.draw_line(rx, py, rx + rw, py, color=_GRID, thickness=1)
                        # 识别结果
                        lname = "RED" if light_color == 1 else (
                            "GRN" if light_color == 2 else (
                                "YEL" if light_color == 3 else "---"))
                        img.draw_string(3, 3, "ROUTE=%d %s" % (latched, "VALID" if latched else "----"),
                                        color=_RED, scale=1.2)
                        img.draw_string(3, 22, "LIGHT=%s conf=%.2f area=%.3f"
                                        % (lname, light_conf, light_area),
                                        color=_YELLOW, scale=1.0)
                        img.draw_string(3, 40, "on=%d %s" % (info.get("on", 0), info.get("why", "")),
                                        color=_RED, scale=1.0)
                        img.draw_string(3, 58, "fps=%d" % int(lfps), color=_GREEN, scale=1.0)
                        # ---- 灯牌：ROI 框（黄）+ 实测发光块（白）----
                        lx, ly, lw, lh = cfg["light_roi"]
                        img.draw_rect(lx, ly, lw, lh, color=_YELLOW, thickness=2)
                        if light_box is not None:
                            bx0, by0, bw0, bh0 = light_box
                            img.draw_rect(bx0, by0, bw0, bh0, color=_WHITE or _GREEN,
                                          thickness=2)
                            img.draw_string(lx + 2, ly + 2, lname, color=_YELLOW, scale=1.4)
                        # 坐标标尺：截图发人看时，能直接读出坐标
                        if DEBUG_RULER:
                            for gx in range(0, cfg["cam_w"], 40):
                                img.draw_line(gx, 0, gx, cfg["cam_h"], color=_GRID, thickness=1)
                                img.draw_string(gx + 1, 90, str(gx), color=_YELLOW, scale=0.7)
                            for gy in range(0, cfg["cam_h"], 40):
                                img.draw_line(0, gy, cfg["cam_w"], gy, color=_GRID, thickness=1)
                                img.draw_string(1, gy + 1, str(gy), color=_YELLOW, scale=0.7)
                        # 右上角：把算法"看到"的 8x8 图案画出来
                        bits = info.get("bits", 0)
                        cell = max(2, 56 // N)
                        bx = cfg["cam_w"] - N * cell - 4
                        for i in range(N):
                            for j in range(N):
                                if bits & (1 << (i * N + j)):
                                    img.draw_rect(bx + j * cell, 4 + i * cell, cell - 1, cell - 1,
                                                  color=_GREEN, thickness=-1)
                    except Exception as e:
                        show_draw_ok = False
                        print("[show] 叠加绘制失败，已关闭叠加，但画面仍会显示:", e)
                        print("[show] 把这一行发我，我按你的固件改绘制调用")
                disp.show(img)

        # ---- 备用看图方式：预览打不开时，定期存一张图到 /root/snap.jpg ----
        # 在 MaixVision 的"文件"面板里反复打开这个文件就能看到"半实时"画面
        if DEBUG_SNAP_S > 0 and (now - last_snap) >= DEBUG_SNAP_S:
            last_snap = now
            try:
                img.save("/root/snap.jpg")
                print("[snap] 已存 /root/snap.jpg（在 MaixVision 文件面板里打开）")
            except Exception as e:
                print("[snap] 存图失败:", e)

        # 日志限频 1Hz，热路径里不打印
        frames += 1
        tick += 1
        acc_n += 1
        if now - last_log_t >= 1.0:
            dt = now - last_log_t if last_log_t else 1.0
            lfps = frames / dt
            frames = 0
            last_log_t = now
            print("fps=%.1f route=%d lock=%d light=%d(%.2f a=%.3f) on=%d h=%d/%d %s"
                  " | read=%.1f conv=%.2f cls=%.2f tot=%.1fms"
                  % (lfps, route, latched, light_color, light_conf, light_area,
                     info.get("on", 0), info.get("h1", -1), info.get("h2", -1),
                     info.get("why", ""),
                     (t_read - t0) * 1000.0, (t_conv - t_read) * 1000.0,
                     (t_cls - t_conv) * 1000.0, (t_cls - t0) * 1000.0))
            if "per" in info:
                print("      三个数字的汉明距离: 1=%d  2=%d  3=%d  （越小越像，差 3 格以内算平手）"
                      % (info["per"][1], info["per"][2], info["per"][3]))
            # 分段耗时：定位 / 采样各占多少，调帧率时看这个
            if DEBUG_TIMING and acc_n > 0:
                print("      [timing] 定位=%.1fms 采样=%.1fms (共折算到每帧)"
                      % (acc_locate / acc_n * 1000.0, acc_cells / acc_n * 1000.0))
            acc_locate = 0.0
            acc_cells = 0.0
            acc_n = 0
            if calib:
                txt, n = grid_ascii(cells, cfg)
                print(txt)
                print("    on=%d/64" % n)

            # --diag：把"我调参需要的东西"一次性打全，并存原始帧
            if diag:
                flat = cells.reshape(64, 3)
                lum = flat.max(axis=1)
                lo = float(np.percentile(lum, 15))
                hi = float(np.percentile(lum, 92))
                idx = np.nonzero((lum - lo) / max(1e-6, hi - lo) >= cfg["on_level"])[0]
                print("---- DIAG ----")
                print("res=%dx%d roi=%s" % (cfg["cam_w"], cfg["cam_h"], cfg["roi"]))
                print("fps=%.1f  on=%d  contrast=%.0f  color_scores=%s"
                      % (lfps, len(idx), hi - lo, info.get("why", "")))
                print("cell_lum=" + ",".join("%.0f" % v for v in lum))
                if len(idx):
                    R, G, B = flat[idx].mean(axis=0)
                    print("lit_rgb=%.0f,%.0f,%.0f  red=%.0f green=%.0f yellow=%.0f"
                          % (R, G, B, R - max(G, B), G - max(R, B), min(R, G) - B))
                name = "diag_%d.png" % int(now)
                try:
                    img.save(name)
                    print("saved:", name)
                except Exception as e:
                    print("save failed:", e)
                print("---- END ----")

        # 单帧耗时超过 50ms 就提示（说明还有别的地方在拖）；每秒最多提示一次
        dt_ms = (t_cls - t0) * 1000.0
        if dt_ms > 50 and now - last_log_t < 1.0:
            if now - slow_warn_t >= 1.0:
                slow_warn_t = now
                print("[warn] frame %.0f ms  (read=%.0f conv=%.1f cls=%.1f)"
                      % (dt_ms, (t_read - t0) * 1000.0, (t_conv - t_read) * 1000.0,
                         (t_cls - t_conv) * 1000.0))


if __name__ == "__main__":
    try:
        sys.exit(main() or 0)
    except KeyboardInterrupt:
        print("\nbye")
