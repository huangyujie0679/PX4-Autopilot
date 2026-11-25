# pn_guidance guidance-command ULog diagnostics -- compact schema
# V22.08U-CF message version 11. Control logic is unchanged; only field names are shortened
# to stay below PX4 Logger/ULog untokenized format-string limit.
# Name map highlights:
# vc_r/f/u=Vc raw/filtered/used; gu_*=gimbal unload; lg_*=LOS guard;
# auth_*=BPN authority; tr/tm/tc/tg_u=terminal response/miss/catchup/gain urgency;
# vc_tgt/vc_sch=terminal Vc cap target/scheduled; fb_*=fallback velocity;
# gld_*=gimbal control load; q_act=actual attitude; *_ok/*_l are validity/limiter flags.

uint64 timestamp
uint32 seq
uint16 version

float32 vc_r
float32 vc_f
float32 vc_u
float32[3] ekf_v
float32 ekf_s
float32 v_tgt
float32 ax_u
float32 ax_lim
float32 v_brk
float32 bpn_s
float32[3] gu_a
float32 gu_n
float32 gu_off
float32 gu_miss
uint8 gu_act
float32 lg_alim
float32 lg_cond
float32 lg_conf
float32 lg_str
float32 pn_n
float32 bpn_cap
float32 bpn_vc
float32 auth_s
float32 auth_gap
float32 tr_u
float32 tm_u
float32 tc_u
float32 tg_u
float32 vc_tgt
float32 vc_sch
float32 tg_relax
float32 ts_floor
float32 tl_floor
float32 imu_age
float32 imu_s
float32 fb10_s
float32 fb_s
float32 fb_b
float32 jerk_lim
float32 slew_lim
float32 lead_ms
uint8 lg_act
uint8 auth_act
uint8 term_act
uint8 vel_src
float32 gld_raw
float32 gld_sch
float32[3] bpn_raw
float32[3] bpn_used
float32[3] acc_ned
float32[4] q_raw
float32[4] q_slew
float32[4] q_cmd
float32[4] q_act
float32 thr_p
float32 thr_o
uint8 state
uint8 rig
uint8 vc_ok
uint8 vel_ok
uint8 guid_ok
uint8 slew_l
uint8 lead_l
uint8 cage_l
uint8 alt_l
