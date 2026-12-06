#!/bin/sh
# 现场标注采集：固定节奏 + 自带标注，产出 tools/score_events.py 能直接吃的 CSV。
#
# 为什么需要这个脚本，而不是让人自己 `--csv run.csv` 然后手写标注：
#
# * `--csv` 是**追加**写的。`data/cal.csv` 就是这么变成两次运行拼在一起的（t_s 从第
#   106 个数据行重新起算），score_events.py 会直接拒收这种文件。本脚本每次生成唯一的
#   新文件名，且拒绝覆盖已有文件。
# * 标注要落在 t_s 上，而 t_s 是本工具开始收包的秒数。人一边来回走一边记时刻记不准，
#   所以节奏由脚本定、人跟着提示做动作，标注就是脚本自己的时刻表。
# * 开机后必须先有一段真正的静止：启动标定是**延期**的，需要一段静止窗；若一开始就走动，
#   标定窗被污染、阈值留在出厂值，整条采集定不出操作点（cal.csv 那份 0.9866 的阈值
#   就是这么来的）。所以第一段固定是静止。
# * 每轮走动后面跟一段**人在房间里静止不动**：这一段回答的正是释放门的问题——停下之后
#   prob 有没有落到 host_release 之下。没有这一段，采集就无法证伪粘滞。
#
# 用法（在跑监控的那台机器上，板上同理）：
#
#   tools/field_capture.sh --cycles 3 --walk 20 --still 30 -- --pps auto --port 5005
#
# 跑完把打印出来的 score_events.py 命令原样贴回去即可。
set -eu

BIN="./csi-motion-monitor"
OUT="."
TAG="walk"
CYCLES=3
IDLE=20
WALK=20
STILL=30
LEAVE=15
EMPTY=20
PREROLL=2          # 本机起来、绑好端口的那段；也是 t_s 与脚本时钟的对齐量
DRY=0
BEEP=1
MON=""

die() { printf '%s\n' "$*" >&2; exit 2; }

while [ $# -gt 0 ]; do
    case "$1" in
        --bin) BIN="$2"; shift 2 ;;
        --out) OUT="$2"; shift 2 ;;
        --tag) TAG="$2"; shift 2 ;;
        --cycles) CYCLES="$2"; shift 2 ;;
        --idle) IDLE="$2"; shift 2 ;;
        --walk) WALK="$2"; shift 2 ;;
        --still) STILL="$2"; shift 2 ;;
        --leave) LEAVE="$2"; shift 2 ;;
        --empty) EMPTY="$2"; shift 2 ;;
        --dry-run) DRY=1; shift ;;
        --no-beep) BEEP=0; shift ;;
        --) shift; break ;;
        -h|--help) sed -n '2,30p' "$0"; exit 0 ;;
        *) die "未知参数 $1（-h 看用法）" ;;
    esac
done

decimal_in_range() {
    case "$1" in
        ''|*[!0-9]*|0[0-9]*) return 1 ;;
    esac
    [ "$1" -ge "$2" ] 2>/dev/null && [ "$1" -le "$3" ] 2>/dev/null
}

decimal_in_range "$CYCLES" 1 100 || die "--cycles 必须为 1 到 100 的整数"
for seconds in "$IDLE" "$WALK" "$STILL" "$LEAVE" "$EMPTY"; do
    decimal_in_range "$seconds" 1 86400 || die "阶段时长必须为 1 到 86400 秒的整数"
done
case "$TAG" in
    ''|.|..|*[!a-zA-Z0-9._-]*) die "--tag 只接受字母、数字、点、短横线和下划线" ;;
esac
[ "$#" -gt 0 ] || die "用 -- 传入监控参数，例如 -- --port 5005 --pps auto"
for given in "$@"; do
    case "$given" in
        --csv|--duration) die "$given 由采集脚本设置" ;;
    esac
done

# 静止段必须长到能让延期标定凑满一个窗：CALIBRATION_BASE_SAMPLES 个评估，评估周期
# 默认 250 ms，即 40 × 250ms = 10s **连续**静止。短于它的静止段不是"标定慢一点"，而是
# **永远标不上**：窗还没凑满人又动了，样本被运动污染、整窗丢弃，整场采集都运行在出厂
# 阈值上，回来才发现这份数据定不出本房间的操作点。常数从这里读、不复制第二份。
SRC=$(dirname "$0")/../src/detect.rs
NEED_SAMPLES=$(sed -n 's/^const CALIBRATION_BASE_SAMPLES: usize = \([0-9]*\);.*/\1/p' "$SRC" 2>/dev/null || true)
EVAL_MS=250
prev=""
for given in "$@"; do
    if [ "$prev" = "--eval-ms" ]; then EVAL_MS="$given"; fi
    prev="$given"
done
decimal_in_range "$EVAL_MS" 1 60000 || die "--eval-ms 必须为 1 到 60000 的整数"
if [ -n "$NEED_SAMPLES" ]; then
    QUIET_NEEDED=$((NEED_SAMPLES * EVAL_MS / 1000 + 1))
else
    QUIET_NEEDED=11  # 读不到 src/detect.rs（板上没有源码）：按出厂常数 40 × 250ms 加 1s
fi
if [ "$IDLE" -lt "$QUIET_NEEDED" ] || [ "$STILL" -lt "$QUIET_NEEDED" ]; then
    die "静止段太短：标定要 ${NEED_SAMPLES:-40} 个评估 × ${EVAL_MS}ms = ${QUIET_NEEDED}s 连续静止，而 --idle/--still 是 ${IDLE}s/${STILL}s。这种采集整场都用出厂阈值，回来只能重采。"
fi

# Reserve a private capture directory so CSV and labels share a unique path.
umask 077
STAMP=$(date +%Y%m%d-%H%M%S)
if [ "$DRY" -eq 1 ]; then
    CAPTURE="$OUT/$TAG-$STAMP.XXXXXX"
else
    mkdir -p -- "$OUT"
    CAPTURE=$(mktemp -d "$OUT/$TAG-$STAMP.XXXXXX") || die "无法创建私有采集目录"
fi
CSV="$CAPTURE/$TAG.csv"
LABELS="$CSV.labels"

# 时刻表一次算完：每段是 NAME A:B（秒，相对本工具 t_s）。
SEGMENTS=""
SEGS_ARG=""
t=$PREROLL
add() {
    SEGMENTS="$SEGMENTS
  $(printf '%6.0f-%-6.0f %s' "$1" "$2" "$3")"
    SEGS_ARG="$SEGS_ARG --seg $3=$1:$2"
}
phase() {
    # phase 名称 动作 时长
    printf '\n>> %5.0fs  %s\n' "$3" "$2"
    if [ "$BEEP" -eq 1 ]; then printf '\a'; fi
    sleep "$3"
}

# 时长在跑之前就要定下来（--duration 是本机自己数秒），所以先把表算出来。
total=$PREROLL
total=$((total + IDLE))
i=1
while [ "$i" -le "$CYCLES" ]; do
    total=$((total + WALK + STILL))
    if [ "$i" -lt "$CYCLES" ]; then total=$((total + IDLE)); fi
    i=$((i + 1))
done
total=$((total + LEAVE + EMPTY + 5))   # 尾巴那 5s 让最后一轮判决落盘

cat <<EOF
采集计划（一次运行 = 一个 CSV = 一套标注）
  文件      $CSV
  监控      $BIN --csv $CSV --duration $total
  总时长    ${total}s
  节奏      静止 ${IDLE}s → [走动 ${WALK}s → 房间静止 ${STILL}s →（回位静止 ${IDLE}s）]×${CYCLES}
            → 走出房间 ${LEAVE}s → 空房 ${EMPTY}s
  说明      走动段请穿过房间并折返；房间静止段是**释放门**的测量，站着别动也别出声；
            空房段是缺席参照。跟着屏幕倒计时做，标注按表记，不需要你看秒表。
EOF

if [ "$DRY" -eq 1 ]; then
    printf '\n(dry-run) 监控额外参数:'
    printf ' <%s>' "$@"
    printf '\n'
    exit 0
fi

command -v "$BIN" >/dev/null 2>&1 || [ -x "$BIN" ] || die "找不到可执行 $BIN（用 --bin 指定）"

printf '\n准备中（本机启动并绑定端口 %ss）...\n' "$PREROLL"
cleanup() {
    if [ -n "$MON" ]; then
        kill "$MON" 2>/dev/null || true
        wait "$MON" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$BIN" "$@" --csv "$CSV" --duration "$total" &
MON=$!
sleep "$PREROLL"
kill -0 "$MON" 2>/dev/null || die "监控进程在预热期间结束"

t=$PREROLL
phase idle "静止：人在房间里待着别动，让启动标定完成" "$IDLE"
add "$t" "$((t + IDLE))" idle; t=$((t + IDLE))
i=1
while [ "$i" -le "$CYCLES" ]; do
    phase walk "走动 $i/$CYCLES：穿过房间并折返" "$WALK"
    add "$t" "$((t + WALK))" walk; t=$((t + WALK))
    phase sit "站定 $i/$CYCLES：人在房间里静止不动（释放门就看这段）" "$STILL"
    add "$t" "$((t + STILL))" sit; t=$((t + STILL))
    if [ "$i" -lt "$CYCLES" ]; then
        phase idle "回位静止 $i/$CYCLES" "$IDLE"
        add "$t" "$((t + IDLE))" idle; t=$((t + IDLE))
    fi
    i=$((i + 1))
done
phase walk "走出房间" "$LEAVE"
add "$t" "$((t + LEAVE))" walk; t=$((t + LEAVE))
phase empty "空房：谁也别进" "$EMPTY"
add "$t" "$((t + EMPTY))" empty; t=$((t + EMPTY))

if wait "$MON"; then
    MON=""
else
    MON=""
    die "监控进程返回错误，CSV 留在 $CAPTURE"
fi

{
    echo "# 采集标注 — $CSV"
    echo "# 生成 tools/field_capture.sh，时间轴是本工具的 t_s（开始收包起算秒数）"
    echo "# 节奏 idle=${IDLE}s walk=${WALK}s still=${STILL}s leave=${LEAVE}s empty=${EMPTY}s"
    echo "$SEGMENTS"
} > "$LABELS"

ROWS=$(wc -l < "$CSV" 2>/dev/null || echo 0)
printf '\n采集结束：%s（%s 行，含表头）\n' "$CSV" "$ROWS"
[ "$ROWS" -gt 1 ] || printf '!!! CSV 只有表头：%s 中没有有效数据，这次采集是空的\n' "$EXTRA"
if [ "$ROWS" -gt 1 ] && ! head -1 "$CSV" | grep -q host_release; then
    printf '!!! 该二进制还没有 host_release 列：现场读不到释放线，请换新二进制再采\n'
fi

printf '\n带回去直接跑（--seg 就是上面那套标注）：\n\n'
CSV_SHELL=$(printf '%s' "$CSV" | sed "s/'/'\\\\''/g")
printf "    python3 tools/score_events.py '%s'%s\n" "$CSV_SHELL" "$SEGS_ARG"
printf '    echo $?   # 2 = 标注事件不足 %s 个，定不出操作点\n\n' 3
printf '现场只想确认采集本身有效，看监控摘要这三行：fusion=jitter / cal=true /\n阈值来源不是 shipped。任一条不满足，先修链路再重采，别急着分析判决。\n'
