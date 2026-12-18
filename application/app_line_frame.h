#ifndef APP_LINE_FRAME_H
#define APP_LINE_FRAME_H
#include <stdint.h>
#include "line_follow.h"

// 本拍使用的传感器快照；bit4为左侧，bit0为右侧。只读一次灰度后生成。
typedef struct {
    uint32_t sequence;             // 灰度采样序号，每次成功发起读取递增。
    uint8_t pattern, valid, searching; // 五路黑白位图、采样有效标志和找线状态。
    uint8_t gap_active, gap_done, segment_done; // 隧道断线跨越状态。
    uint8_t stop_reason; // 0正常；1许可/周期；3/4采样；8偏差；10/11/12恢复；14目标写入；16隧道超时。
    ChassisSpeed target;           // 本拍提交给底盘的速度目标。
    int8_t last_track_side; // 最近可靠线组侧向，+左/-右。
    int8_t merge_direction;        // 当前汇合方向：+左、-右、0关闭。
    uint8_t merge_valid, merge_accepted; // 可靠汇合历史是否有效、候选是否已采纳。
    float merge_offset, merge_age;  // 汇合可靠偏差及其年龄，毫米/秒。
    float dt_s;                    // 本次灰度采样的实际间隔，秒。
    uint8_t merge_crossing;        // 当前是否处于汇合接线动作。
    int8_t curve_entry_side, curve_exit_side; // 汇合预期侧与已触发接线侧。
    int8_t curve_noise_side; // 汇合噪音侧；曲线接线应从反侧触发。
    uint8_t curve_noise_count;     // 已记录的曲线噪音信号次数。
    uint8_t curve_reference_valid;// 曲线汇合噪音侧基准是否已锁定。
    float curve_wait_s;            // 等待曲线对侧接线信号的时间，秒。
    uint8_t curve_waiting; // 已锁定基准，正在等待有效出口。
    uint8_t merge_candidate; // 候选试接中，尚未提交可靠历史。
    float merge_candidate_offset, merge_trusted_wz;
    uint8_t merge_stop_reason; // 0无，1无历史，2恢复超时，3等待对侧出口超时。
    uint8_t merge_recovery; // 0无，1全白，2选组/窄线待确认。
    float merge_recovery_s; // 本次汇合累计恢复时间。
} RemoteLineSample;

typedef struct {
    LineTrackState *follow;        // 通用循迹运行状态共享指针。
    RemoteLineSample *sample;      // 当前循迹诊断快照共享指针。
} AppLineFrame;
#endif
